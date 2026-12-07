#include "ctrl_service.hpp"

#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include "dspmap_text.hpp"
#include "esp_log.h"
#include "nvs.h"

namespace dsproamp::dspmap {

namespace {
constexpr const char *kTag = "dspmap_ctrl";
constexpr const char *kNvsNamespace = "dspctrl";
constexpr const char *kNvsLru = "lru";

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
}  // namespace

void CtrlService::init(dsp::Adau1701Dsp *dsp, audio::AudioManager *audio) {
    dsp_ = dsp;
    audio_ = audio;
    if (mutex_ == nullptr) {
        mutex_ = xSemaphoreCreateMutex();
    }
}

void CtrlService::lock() const {
    if (mutex_ != nullptr) {
        xSemaphoreTake(mutex_, portMAX_DELAY);
    }
}

void CtrlService::unlock() const {
    if (mutex_ != nullptr) {
        xSemaphoreGive(mutex_);
    }
}

void CtrlService::stage(const uint8_t *buf, size_t len) {
    if (!build_ctrl_table(buf, len, pending_)) {
        ESP_LOGW(kTag, "Enregistrement CTRL invalide : aucun controle pour cette map");
        pending_.count = 0;
    }
}

bool CtrlService::stage_checked(const uint8_t *buf, size_t len) {
    return build_ctrl_table(buf, len, pending_);
}

void CtrlService::activate(uint32_t profile_id, bool carry_current) {
    static CtrlBlob src;  // hors pile : appels séquentiels (tâche du répartiteur / boot)
    src.count = 0;

    lock();
    const bool same_profile = profile_known_ && profile_id_ == profile_id;
    const bool save_old = dirty_ && profile_known_ && !same_profile && !carry_current;
    if (carry_current || same_profile) {
        src.count = table_.count;
        for (uint8_t i = 0; i < table_.count; ++i) {
            src.e[i] = {table_.items[i].id, table_.items[i].addr, table_.items[i].def, vals_[i]};
        }
    }
    unlock();

    if (save_old) {
        save_now();  // réglages de la map sortante rangés avant la bascule
    }
    if (!carry_current && !same_profile) {
        nvs_handle_t h = 0;
        if (nvs_open(kNvsNamespace, NVS_READONLY, &h) == ESP_OK) {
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

    lock();
    table_ = pending_;
    for (uint8_t i = 0; i < table_.count; ++i) {
        const CtrlItem &it = table_.items[i];
        float v = it.def;
        // Valeur conservée seulement si le réglage est le même (id, adresse) et que l'appli
        // n'a pas envoyé une nouvelle valeur initiale : sinon la valeur de la map gagne.
        for (uint16_t k = 0; k < src.count; ++k) {
            if (src.e[k].id == it.id && src.e[k].addr == it.addr && src.e[k].def == it.def) {
                v = it.clamp(src.e[k].val);
                break;
            }
        }
        vals_[i] = v;
    }
    profile_id_ = profile_id;
    profile_known_ = true;
    dirty_ = true;
    dirty_since_ms_ = text::now_ms();
    unlock();
    gen_.fetch_add(1);
}

void CtrlService::apply_all() {
    if (dsp_ == nullptr || !dsp_->is_present()) {
        return;
    }
    // Un contrôle à la fois : copie du contrôle et de sa valeur sous verrou, calcul des mots
    // (filtre, table de compresseur : plusieurs mots, à la fs courante) et écriture hors verrou.
    const float fs = dsp_->sample_rate_hz();
    int32_t words[kCtrlMaxWords];
    for (uint8_t i = 0;; ++i) {
        CtrlItem item{};
        float value = 0.0f;
        bool have = false;
        lock();
        if (i < table_.count) {
            item = table_.items[i];
            value = vals_[i];
            have = true;
        }
        unlock();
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

void CtrlService::poll(int64_t now) {
    bool due = false;
    if (mutex_ == nullptr || xSemaphoreTake(mutex_, 0) == pdTRUE) {
        due = dirty_ && (now - dirty_since_ms_) >= kSaveDelayMs;
        if (mutex_ != nullptr) {
            xSemaphoreGive(mutex_);
        }
    }
    if (due) {
        save_now();
    }
}

void CtrlService::save_now() {
    static CtrlBlob blob;  // hors pile
    lock();
    blob.version = 1;
    blob.count = table_.count;
    for (uint8_t i = 0; i < table_.count; ++i) {
        blob.e[i] = {table_.items[i].id, table_.items[i].addr, table_.items[i].def, vals_[i]};
    }
    const uint32_t pid = profile_id_;
    const bool known = profile_known_;
    dirty_ = false;
    unlock();
    if (!known) {
        return;
    }

    nvs_handle_t h = 0;
    esp_err_t err = nvs_open(kNvsNamespace, NVS_READWRITE, &h);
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

    // LRU des maps mémorisées : la plus ancienne est effacée au-delà de kMaxProfiles
    uint32_t lru[kMaxProfiles] = {};
    size_t lru_sz = sizeof(lru);
    if (nvs_get_blob(h, kNvsLru, lru, &lru_sz) != ESP_OK || lru_sz != sizeof(lru)) {
        std::memset(lru, 0, sizeof(lru));
    }
    uint32_t next[kMaxProfiles] = {};
    size_t w = 0;
    if (blob.count > 0) {
        next[w++] = pid;
    }
    for (size_t i = 0; i < kMaxProfiles; ++i) {
        if (lru[i] == 0 || lru[i] == pid) {
            continue;
        }
        if (w < kMaxProfiles) {
            next[w++] = lru[i];
        } else {
            char old_key[12];
            ctrl_key(lru[i], old_key);
            nvs_erase_key(h, old_key);
        }
    }
    nvs_set_blob(h, kNvsLru, next, sizeof(next));
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    if (err != ESP_OK) {
        ESP_LOGW(kTag, "NVS controles : sauvegarde echouee (%s)", esp_err_to_name(err));
    }
}

bool CtrlService::owns_addr(uint16_t addr) const {
    lock();
    const bool owned = table_.owns_addr(addr);
    unlock();
    return owned;
}

uint8_t CtrlService::count() const {
    lock();
    const uint8_t n = table_.count;
    unlock();
    return n;
}

bool CtrlService::at(uint8_t index, CtrlItem &out_item, float &out_value) const {
    bool ok = false;
    lock();
    if (index < table_.count) {
        out_item = table_.items[index];
        out_value = vals_[index];
        ok = true;
    }
    unlock();
    return ok;
}

bool CtrlService::get(uint16_t id, float &out_value) const {
    bool ok = false;
    lock();
    const int i = table_.index_of(id);
    if (i >= 0) {
        out_value = vals_[i];
        ok = true;
    }
    unlock();
    return ok;
}

esp_err_t CtrlService::set(uint16_t id, float value) {
    uint16_t addr = 0;
    int32_t words[kCtrlMaxWords]{};
    size_t n_words = 0;
    float v = 0.0f;
    bool ok = false;
    const float fs = (dsp_ != nullptr) ? dsp_->sample_rate_hz() : 48000.0f;
    lock();
    const int i = table_.index_of(id);
    if (i >= 0) {
        const CtrlItem &it = table_.items[i];
        v = it.clamp(value);
        if (it.family == CtrlFamily::Bool) {
            v = (v >= 0.5f) ? 1.0f : 0.0f;
        } else if (it.family == CtrlFamily::Index) {
            v = std::round(v);
        }
        n_words = encode_ctrl_value(it, v, fs, words, kCtrlMaxWords);
        ok = n_words > 0;
        if (ok) {
            vals_[i] = v;
            addr = it.addr;
            dirty_ = true;
            dirty_since_ms_ = text::now_ms();
        }
    }
    unlock();
    if (!ok) {
        return (i < 0) ? ESP_ERR_NOT_FOUND : ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = ESP_OK;
    if (audio_ != nullptr) {
        err = audio_->write_dsp_params(addr, words, n_words);  // sous verrou audio (pas pendant un rechargement)
    } else if (dsp_ != nullptr && dsp_->is_present()) {
        err = dsp_->safeload_write(addr, words, n_words);
    }
    if (event_cb_ != nullptr) {
        char evt[48];
        std::snprintf(evt, sizeof(evt), "EVT:CTRL,%u,%.3f", static_cast<unsigned>(id), static_cast<double>(v));
        event_cb_(evt, event_ctx_);
    }
    return err;
}

esp_err_t CtrlService::handle_line(const char *line, EventFn emit, void *emit_ctx) {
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

    if (text::equals_ci(arg, "LIST")) {
        CtrlItem it{};
        float v = 0.0f;
        uint8_t listed = 0;
        for (uint8_t i = 0; at(i, it, v); ++i) {
            std::snprintf(out, sizeof(out), "CTRL:ITEM,%u,%u,%.3f,%.3f,%.3f,%.3f,%s\n",
                          static_cast<unsigned>(it.id), static_cast<unsigned>(it.family),
                          static_cast<double>(it.min), static_cast<double>(it.max),
                          static_cast<double>(it.step), static_cast<double>(v), it.label);
            emit(out, emit_ctx);
            ++listed;
        }
        std::snprintf(out, sizeof(out), "CTRL:END,%u\n", static_cast<unsigned>(listed));
        emit(out, emit_ctx);
        return ESP_OK;
    }

    const bool is_get = text::starts_with_ci(arg, "GET,");
    const bool is_set = text::starts_with_ci(arg, "SET,");
    if (!is_get && !is_set) {
        emit("CTRL:ERR,CMD_INCONNUE\n", emit_ctx);
        return ESP_ERR_INVALID_ARG;
    }
    const char *id_str = arg + 4;
    const char *comma = std::strchr(id_str, ',');
    const size_t id_len = (comma != nullptr) ? static_cast<size_t>(comma - id_str) : std::strlen(id_str);
    uint32_t id = 0;
    if (!text::parse_u32_dec(id_str, id_len, id) || id > 0xFFFF || (is_get && comma != nullptr) ||
        (is_set && comma == nullptr)) {
        emit(is_get ? "CTRL:ERR,GET,BAD_ARGS\n" : "CTRL:ERR,SET,BAD_ARGS\n", emit_ctx);
        return ESP_ERR_INVALID_ARG;
    }
    if (is_set) {
        float value = 0.0f;
        if (!text::parse_float(comma + 1, value)) {
            emit("CTRL:ERR,SET,BAD_VALUE\n", emit_ctx);
            return ESP_ERR_INVALID_ARG;
        }
        const esp_err_t err = set(static_cast<uint16_t>(id), value);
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
    if (!get(static_cast<uint16_t>(id), v)) {
        emit("CTRL:ERR,GET,UNKNOWN_ID\n", emit_ctx);
        return ESP_ERR_NOT_FOUND;
    }
    std::snprintf(out, sizeof(out), "CTRL:VAL,%u,%.3f\n", static_cast<unsigned>(id), static_cast<double>(v));
    emit(out, emit_ctx);
    return ESP_OK;
}

}  // namespace dsproamp::dspmap
