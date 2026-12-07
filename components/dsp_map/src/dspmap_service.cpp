#include "dspmap_service.hpp"
#include "dspmap_text.hpp"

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
using text::equals_ci;
using text::parse_hex_u32;
using text::parse_u32_dec;
using text::split2;
using text::starts_with_ci;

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

struct DdmpLoaderCtx {
    dsp::Adau1701Dsp *dsp = nullptr;
    const uint8_t *buf = nullptr;
    size_t len = 0;
};
}  // namespace

DspMapService::~DspMapService() {
    rx_.reset();
    free_ram_map();
}

void DspMapService::free_ram_map() {
    ram_map_valid_ = false;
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
        profiles_.publish(buf, len, active_name_);
    } else {
        // Map embarquée absente/corrompue : image SigmaStudio historique (non relisible)
        std::snprintf(active_name_, sizeof(active_name_), "Duodeca Factory (legacy)");
        active_payload_crc32_ = 0;
        active_len_ = 0;
        active_roles_ = static_cast<uint16_t>((dsp_ != nullptr) ? dsp_->role_count() : 24);
        active_version_ = 1;
        active_meta_ = ddmp::DdmpMeta{};
        active_prog_digest_ = 0;
        profiles_.publish(nullptr, 0, active_name_);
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
        profiles_.publish(buf, total_len, active_name_);
    }
    if (audio_ != nullptr) {
        audio_->set_map_rate_family(active_meta_.max_rate_family);
    }
}

// ---------------------------------------------------------------------------
// Initialisation et chargement au démarrage
// ---------------------------------------------------------------------------

esp_err_t DspMapService::init(dsp::Adau1701Dsp *dsp, amp::Tas5760mAmp *amps,
                              audio::AudioManager *audio, cfg::ConfigManager *config) {
    dsp_ = dsp;
    amps_ = amps;
    audio_ = audio;
    config_ = config;
    ctrl_.init(dsp_, audio_);
    profiles_.init(audio_, config_, &ctrl_);
    rx_.init(&store_, &ctrl_);
    if (audio_ != nullptr) {
        // Les contrôles sont réécrits avec EQ / délais (chargement de map, changement de fs)
        audio_->set_post_apply_callback(&CtrlService::apply_all_cb, &ctrl_);
        audio_->set_mux_resolver(&MapProfileService::mux_resolver_cb, &profiles_);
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
                    profiles_.stage(flash_buf, flash_len);
                    ctrl_.stage(flash_buf, flash_len);
                    profiles_.activate_pending();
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
    profiles_.stage_from_active();
    ctrl_.stage(dsp::builtin_map_data(), dsp::builtin_map_size());
    profiles_.activate_pending();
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
    ctrl_.poll(now);  // sauvegarde différée des contrôles en NVS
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
        return rx_.data(arg + 5, reply_buf, reply_buf_sz);
    }
    if (starts_with_ci(arg, "READ,")) {
        return handle_read(arg + 5, reply_buf, reply_buf_sz);
    }
    if (starts_with_ci(arg, "END")) {
        if (arg[3] != '\0') {
            std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,END,BAD_ARGS\n");
            return ESP_ERR_INVALID_ARG;
        }
        return rx_.end(reply_buf, reply_buf_sz);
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
    uint32_t total_len = 0;
    uint32_t crc_val = 0;
    const esp_err_t perr = MapReceiver::parse_begin(arg, total_len, crc_val, reply_buf, reply_buf_sz);
    if (perr != ESP_OK) {
        return perr;
    }

    rx_.reset();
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

    rx_.open(slot, total_len, crc_val);

    ESP_LOGI(kTag, "DSPMAP:BEGIN len=%lu crc=0x%08lX -> slot %s (heap libre=%u o)",
             static_cast<unsigned long>(total_len), static_cast<unsigned long>(crc_val),
             (slot == kSlotAOffset) ? "A" : "B",
             static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_8BIT)));
    std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:OK,BEGIN,%u\n",
                  static_cast<unsigned>(MapReceiver::kChunkMaxBytes));
    return ESP_OK;
}

esp_err_t DspMapService::handle_load(char *reply_buf, size_t reply_buf_sz) {
    const uint8_t *staged = rx_.data();
    if (!rx_.validated()) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,LOAD,NO_MAP\n");
        return ESP_ERR_INVALID_STATE;
    }
    if (dsp_ == nullptr || !dsp_->is_present()) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,LOAD,NO_DSP\n");
        return ESP_ERR_NOT_FOUND;
    }

    const ddmp::DdmpMeta meta = ddmp::read_meta(staged, rx_.length());
    DdmpLoaderCtx ctx{dsp_, staged, rx_.length()};
    profiles_.stage(staged, rx_.length());
    ctrl_.stage(staged, rx_.length());
    esp_err_t err = ESP_OK;
    if (audio_ != nullptr) {
        err = audio_->execute_dsp_reload(loader_ddmp_cb, &ctx, false,
                                         rx_.header().sample_rate_mode, meta.max_rate_family,
                                         &MapProfileService::activate_pending_cb, &profiles_);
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
    const size_t len = rx_.length();
    const ddmp::DdmpHeader hdr = rx_.header();
    free_ram_map();
    if (rx_.committed()) {
        ddmp::DdmpHeader saved{};
        ddmp::parse_and_validate_header(staged, ddmp::kHeaderSize, saved);
        set_active_ddmp(MapOrigin::Flash, saved, len, saved.seq, staged);
        flash_slot_offset_ = rx_.slot();
    } else {
        ram_slot_ = rx_.slot();
        std::memcpy(ram_hdr_raw_, rx_.header_raw(), sizeof(ram_hdr_raw_));
        ram_map_valid_ = true;
        set_active_ddmp(MapOrigin::Ram, hdr, len, 0, staged);
    }
    rx_.reset();
    profiles_.apply_source_after_reload();
    std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:OK,LOAD\n");
    return ESP_OK;
}

esp_err_t DspMapService::handle_save(char *reply_buf, size_t reply_buf_sz) {
    size_t slot = 0;
    const uint8_t *hdr_raw = nullptr;
    size_t len = 0;
    bool from_ram_map = false;
    if (rx_.validated()) {
        slot = rx_.slot();
        hdr_raw = rx_.header_raw();
        len = rx_.length();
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
        rx_.mark_committed();  // un DSPMAP:LOAD qui suit la rend map flash active
    }

    std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:OK,SAVE,%lu\n", static_cast<unsigned long>(seq));
    return ESP_OK;
}

esp_err_t DspMapService::handle_abort(char *reply_buf, size_t reply_buf_sz) {
    rx_.reset();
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
        profiles_.stage(dsp::builtin_map_data(), dsp::builtin_map_size());
    } else {
        profiles_.stage_legacy();
    }
    ctrl_.stage(dsp::builtin_map_data(), dsp::builtin_map_size());
    esp_err_t err = ESP_OK;
    if (audio_ != nullptr) {
        err = audio_->execute_dsp_reload(loader_builtin_cb, dsp_, true, 0, meta.max_rate_family,
                                         &MapProfileService::activate_pending_cb, &profiles_);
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
    profiles_.apply_source_after_reload();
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
                  static_cast<unsigned long>(profiles_.active_profile_id()),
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
        !parse_u32_dec(len_str, std::strlen(len_str), len) || len == 0 || len > MapReceiver::kChunkMaxBytes) {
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

    uint8_t data[MapReceiver::kChunkMaxBytes];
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
    const uint8_t *buf = rx_.data();
    if (!rx_.validated()) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,UPDATE,NO_MAP\n");
        return ESP_ERR_INVALID_STATE;
    }
    if (active_len_ == 0) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,UPDATE,LEGACY_MAP\n");
        return ESP_ERR_NOT_SUPPORTED;
    }
    // Empreinte mémorisée à l'activation : la map active n'est ni copiée ni relue
    if (ddmp::program_digest(buf, rx_.length()) != active_prog_digest_) {
        // Programme différent : il faut un vrai chargement (DSPMAP:LOAD), avec coupure audio
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,UPDATE,PROGRAM_DIFFERS\n");
        return ESP_ERR_INVALID_STATE;
    }

    const size_t len = rx_.length();
    uint32_t seq = 0;
    const bool to_ram = (active_origin_ == MapOrigin::Ram);
    if (!to_ram) {
        if (!store_.is_ready()) {
            std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,UPDATE,NO_PART\n");
            return ESP_ERR_INVALID_STATE;
        }
        esp_err_t err = store_.commit_staging(rx_.slot(), rx_.header_raw(), seq);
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
    ctrl_.stage(buf, len);

    free_ram_map();
    if (to_ram) {
        ram_slot_ = rx_.slot();
        std::memcpy(ram_hdr_raw_, rx_.header_raw(), sizeof(ram_hdr_raw_));
        ram_map_valid_ = true;
        set_active_ddmp(MapOrigin::Ram, rx_.header(), len, 0, buf);
    } else {
        ddmp::DdmpHeader saved{};
        ddmp::parse_and_validate_header(buf, ddmp::kHeaderSize, saved);
        set_active_ddmp(MapOrigin::Flash, saved, len, seq, buf);
        flash_slot_offset_ = rx_.slot();
        flash_valid_ = true;
    }
    rx_.reset();

    profiles_.rekey_active();  // libellés / structure mis à jour : réglages en cours conservés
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
// Adresses réservées au firmware (rôles, contrôles)
// ---------------------------------------------------------------------------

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
    return ctrl_.owns_addr(addr);
}

}  // namespace dsproamp::dspmap
