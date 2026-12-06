// Simulateur PC du service des maps : le VRAI code de components/dsp_map (réception DSPMAP,
// stockage flash A/B, profil IHM, contrôles CTRL) compilé avec des substituts d'ESP-IDF
// (test/host/sim) : flash NOR de 64 Ko projetée en mémoire, NVS en mémoire, faux DSP / audio /
// réglages. Le tas n'est pas limité : on vérifie la logique et l'usage de la flash.
//
// Lancé par Python/tests/test_map_zoo.py. Une ligne par commande sur l'entrée :
//   DSPMAP:... / DSPPARAM:... / CTRL:...   ligne du protocole, réponse(s) imprimée(s) telles quelles
//   SIM:REBOOT                              redémarrage (flash et NVS conservées) -> SIM:BOOT,<err>
//   SIM:STATS                               SIM:STATS,<violations NOR>,<effacements>,<octets écrits>
//   SIM:RATE,<44|48|88|96>                  fréquence d'échantillonnage courante de l'ampli
//   SIM:LOG,<0|1>                           journaux ESP_LOG sur stderr
//   SIM:TICK,<ms>                           avance l'horloge et appelle poll() (sauvegarde NVS)
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "audio_manager.hpp"
#include "config_manager.hpp"
#include "dspmap_service.hpp"
#include "esp_partition.h"
#include "esp_timer.h"
#include "nvs.h"
#include "tas5760m.hpp"

using namespace dsproamp;

int g_sim_log = 0;

// ---------------------------------------------------------------------------------------------
// ESP-IDF : erreurs, horloge, FreeRTOS
// ---------------------------------------------------------------------------------------------
const char *esp_err_to_name(esp_err_t code) {
    switch (code) {
        case ESP_OK: return "ESP_OK";
        case ESP_FAIL: return "ESP_FAIL";
        case ESP_ERR_NO_MEM: return "ESP_ERR_NO_MEM";
        case ESP_ERR_INVALID_ARG: return "ESP_ERR_INVALID_ARG";
        case ESP_ERR_INVALID_STATE: return "ESP_ERR_INVALID_STATE";
        case ESP_ERR_INVALID_SIZE: return "ESP_ERR_INVALID_SIZE";
        case ESP_ERR_NOT_FOUND: return "ESP_ERR_NOT_FOUND";
        case ESP_ERR_NOT_SUPPORTED: return "ESP_ERR_NOT_SUPPORTED";
        case ESP_ERR_TIMEOUT: return "ESP_ERR_TIMEOUT";
        case ESP_ERR_INVALID_CRC: return "ESP_ERR_INVALID_CRC";
        case ESP_ERR_NVS_NOT_FOUND: return "ESP_ERR_NVS_NOT_FOUND";
        default: return "ESP_ERR_UNKNOWN";
    }
}

static int64_t g_now_us = 1000000;
int64_t esp_timer_get_time(void) { return g_now_us; }

static int g_mutex_dummy;
SemaphoreHandle_t xSemaphoreCreateMutex(void) { return &g_mutex_dummy; }
BaseType_t xSemaphoreTake(SemaphoreHandle_t, TickType_t) { return pdTRUE; }
BaseType_t xSemaphoreGive(SemaphoreHandle_t) { return pdTRUE; }
void vSemaphoreDelete(SemaphoreHandle_t) {}

// ---------------------------------------------------------------------------------------------
// Flash NOR simulée (partition dspmap 64 Ko) : l'écriture ne fait que passer des bits à 0
// ---------------------------------------------------------------------------------------------
static uint8_t g_flash[0x10000];
static unsigned long g_nor_violations = 0;  // écriture d'un octet non effacé avec une autre valeur
static unsigned long g_erase_count = 0;
static unsigned long g_write_bytes = 0;
static const esp_partition_t g_part = {ESP_PARTITION_TYPE_DATA, 0x40, 0x3f0000, 0x10000, 4096, "dspmap"};

const esp_partition_t *esp_partition_find_first(esp_partition_type_t, esp_partition_subtype_t, const char *) {
    return &g_part;
}
esp_err_t esp_partition_read(const esp_partition_t *, size_t off, void *dst, size_t len) {
    if (off + len > sizeof(g_flash)) return ESP_ERR_INVALID_SIZE;
    std::memcpy(dst, g_flash + off, len);
    return ESP_OK;
}
esp_err_t esp_partition_write(const esp_partition_t *, size_t off, const void *src, size_t len) {
    if (off + len > sizeof(g_flash)) return ESP_ERR_INVALID_SIZE;
    const auto *s = static_cast<const uint8_t *>(src);
    for (size_t i = 0; i < len; ++i) {
        if (g_flash[off + i] != 0xFF && g_flash[off + i] != s[i]) ++g_nor_violations;
        g_flash[off + i] &= s[i];
    }
    g_write_bytes += len;
    return ESP_OK;
}
esp_err_t esp_partition_erase_range(const esp_partition_t *, size_t off, size_t len) {
    if ((off % 4096) != 0 || (len % 4096) != 0 || off + len > sizeof(g_flash)) return ESP_ERR_INVALID_ARG;
    std::memset(g_flash + off, 0xFF, len);
    g_erase_count += len / 4096;
    return ESP_OK;
}
esp_err_t esp_partition_mmap(const esp_partition_t *, size_t off, size_t len, esp_partition_mmap_memory_t,
                             const void **out_ptr, esp_partition_mmap_handle_t *out_handle) {
    if (off + len > sizeof(g_flash)) return ESP_ERR_INVALID_SIZE;
    *out_ptr = g_flash + off;
    *out_handle = 1;
    return ESP_OK;
}

// ---------------------------------------------------------------------------------------------
// NVS en mémoire (survit à SIM:REBOOT)
// ---------------------------------------------------------------------------------------------
static std::map<std::string, std::vector<uint8_t>> g_nvs;
static std::vector<std::string> g_nvs_handles;

esp_err_t nvs_open(const char *ns, nvs_open_mode_t, nvs_handle_t *out) {
    g_nvs_handles.push_back(ns);
    *out = static_cast<nvs_handle_t>(g_nvs_handles.size());
    return ESP_OK;
}
void nvs_close(nvs_handle_t) {}
esp_err_t nvs_commit(nvs_handle_t) { return ESP_OK; }
static std::string nvs_key(nvs_handle_t h, const char *key) { return g_nvs_handles.at(h - 1) + "/" + key; }
esp_err_t nvs_get_u8(nvs_handle_t h, const char *key, uint8_t *out) {
    auto it = g_nvs.find(nvs_key(h, key));
    if (it == g_nvs.end() || it->second.size() != 1) return ESP_ERR_NVS_NOT_FOUND;
    *out = it->second[0];
    return ESP_OK;
}
esp_err_t nvs_set_u8(nvs_handle_t h, const char *key, uint8_t v) {
    g_nvs[nvs_key(h, key)] = {v};
    return ESP_OK;
}
esp_err_t nvs_get_blob(nvs_handle_t h, const char *key, void *out, size_t *len) {
    auto it = g_nvs.find(nvs_key(h, key));
    if (it == g_nvs.end()) return ESP_ERR_NVS_NOT_FOUND;
    if (out == nullptr) {
        *len = it->second.size();
        return ESP_OK;
    }
    if (*len < it->second.size()) return ESP_ERR_INVALID_SIZE;
    std::memcpy(out, it->second.data(), it->second.size());
    *len = it->second.size();
    return ESP_OK;
}
esp_err_t nvs_set_blob(nvs_handle_t h, const char *key, const void *v, size_t len) {
    const auto *p = static_cast<const uint8_t *>(v);
    g_nvs[nvs_key(h, key)] = std::vector<uint8_t>(p, p + len);
    return ESP_OK;
}
esp_err_t nvs_erase_key(nvs_handle_t h, const char *key) {
    return g_nvs.erase(nvs_key(h, key)) ? ESP_OK : ESP_ERR_NVS_NOT_FOUND;
}

// ---------------------------------------------------------------------------------------------
// Faux DSP : mêmes contrôles que le vrai chargeur, Parameter RAM et rôles en mémoire
// ---------------------------------------------------------------------------------------------
namespace dsproamp::dsp {
extern const uint8_t kBuiltinMapBytes[];
extern const size_t kBuiltinMapLen;
const uint8_t *builtin_map_data() { return kBuiltinMapBytes; }
size_t builtin_map_size() { return kBuiltinMapLen; }

namespace {
uint16_t le16(const uint8_t *p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }
}  // namespace

Adau1701Dsp::Adau1701Dsp() {}
Adau1701Dsp::~Adau1701Dsp() {}
esp_err_t Adau1701Dsp::probe() {
    present_ = true;
    return ESP_OK;
}
void Adau1701Dsp::install_roles_from_ddmp(const uint8_t *buf, size_t len) {
    role_count_ = 0;
    for (size_t pos = le16(buf + 6); pos + 6 <= len;) {
        const uint8_t type = buf[pos];
        const uint16_t addr = le16(buf + pos + 2);
        const uint16_t rl = le16(buf + pos + 4);
        const uint8_t *d = buf + pos + 6;
        if (type == kDdmpRecRole && role_count_ < kMaxRoles) {
            roles_[role_count_++] = {le16(d), addr, le16(d + 2), static_cast<uint16_t>(rl == 6 ? le16(d + 4) : 0)};
        }
        pos += 6U + rl;
    }
}
esp_err_t Adau1701Dsp::load_ddmp_buffer(const uint8_t *buf, size_t len) {
    if (check_ddmp_records(buf, len) != DdmpCheck::Ok) return ESP_ERR_INVALID_ARG;
    for (size_t pos = le16(buf + 6); pos + 6 <= len;) {
        const uint8_t type = buf[pos];
        const uint8_t ws = buf[pos + 1];
        const uint16_t addr = le16(buf + pos + 2);
        const uint16_t rl = le16(buf + pos + 4);
        const uint8_t *d = buf + pos + 6;
        if (type == kDdmpRecWrite && addr < kParamRamWords && ws == 4) {
            for (size_t i = 0; i < rl / 4U && addr + i < kParamRamWords; ++i) {
                param_shadow_[addr + i] = static_cast<int32_t>((uint32_t(d[4 * i]) << 24) | (uint32_t(d[4 * i + 1]) << 16) |
                                                               (uint32_t(d[4 * i + 2]) << 8) | uint32_t(d[4 * i + 3]));
            }
        }
        pos += 6U + rl;
    }
    install_roles_from_ddmp(buf, len);
    return ESP_OK;
}
esp_err_t Adau1701Dsp::load_program() { return load_ddmp_buffer(builtin_map_data(), builtin_map_size()); }
void Adau1701Dsp::use_builtin_roles() { install_roles_from_ddmp(builtin_map_data(), builtin_map_size()); }
size_t Adau1701Dsp::role_count() const { return role_count_; }
size_t Adau1701Dsp::copy_roles(RoleEntry *out, size_t max_count) const {
    const size_t n = (role_count_ < max_count) ? role_count_ : max_count;
    std::memcpy(out, roles_, n * sizeof(RoleEntry));
    return n;
}
esp_err_t Adau1701Dsp::safeload_write(uint16_t start, const int32_t *words, size_t count) {
    if (start + count > kParamRamWords) return ESP_ERR_INVALID_ARG;
    for (size_t i = 0; i < count; ++i) param_shadow_[start + i] = words[i] & 0x0FFFFFFF;
    return ESP_OK;
}
void Adau1701Dsp::read_param_shadow(uint16_t start, int32_t *out, size_t count) const {
    for (size_t i = 0; i < count; ++i) out[i] = (start + i < kParamRamWords) ? param_shadow_[start + i] : 0;
}
esp_err_t Adau1701Dsp::set_double_speed(bool) { return ESP_OK; }
esp_err_t Adau1701Dsp::set_source_mux(uint8_t) { return ESP_OK; }
}  // namespace dsproamp::dsp

// ---------------------------------------------------------------------------------------------
// Faux ampli, réglages et gestionnaire audio (ordre du vrai execute_dsp_reload)
// ---------------------------------------------------------------------------------------------
namespace dsproamp::amp {
esp_err_t Tas5760mAmp::set_sleep(bool) { return ESP_OK; }
}  // namespace dsproamp::amp

namespace dsproamp::cfg {
ConfigManager::~ConfigManager() {}
void ConfigManager::mark_dirty(SaveMask) {}
bool ConfigManager::lock(uint32_t, const char *) const { return true; }
void ConfigManager::unlock() const {}
esp_err_t ConfigManager::activate_map_profile(uint32_t profile_id, uint32_t, MapSeedFn seed, void *seed_ctx,
                                              bool *out_changed) {
    const bool changed = profile_id != map_profile_id_;
    if (changed && seed != nullptr) seed(config_, seed_ctx);
    map_profile_id_ = profile_id;
    if (out_changed != nullptr) *out_changed = changed;
    return ESP_OK;
}
esp_err_t ConfigManager::rekey_map_profile(uint32_t profile_id, uint32_t) {
    map_profile_id_ = profile_id;
    return ESP_OK;
}
}  // namespace dsproamp::cfg

namespace dsproamp::audio {
AudioManager::~AudioManager() {}
esp_err_t AudioManager::attach_devices(dsp::Adau1701Dsp *dsp, amp::Tas5760mAmp *amps, clock::Si5351Clock *,
                                       cfg::ConfigManager *config) {
    dsp_ = dsp;
    amps_ = amps;
    config_ = config;
    return ESP_OK;
}
esp_err_t AudioManager::select_sample_rate(SampleRate rate, bool) {
    current_rate_.store(static_cast<uint8_t>(rate));
    return ESP_OK;
}
esp_err_t AudioManager::select_source(AudioSource source) {
    current_source_.store(static_cast<uint8_t>(source));
    return ESP_OK;
}
esp_err_t AudioManager::write_dsp_params(uint16_t addr, const int32_t *words, size_t count) {
    return dsp_->safeload_write(addr, words, count);
}
esp_err_t AudioManager::apply_all_eq_bands() {
    if (post_apply_cb_ != nullptr) post_apply_cb_(post_apply_ctx_);
    return ESP_OK;
}
esp_err_t AudioManager::execute_dsp_reload(esp_err_t (*loader_fn)(void *ctx), void *ctx, bool, uint8_t,
                                           uint8_t map_rate_family, void (*pre_apply_fn)(void *ctx),
                                           void *pre_apply_ctx) {
    const SampleRate cur = static_cast<SampleRate>(current_rate_.load());
    if ((cur == SampleRate::Rate88k2 || cur == SampleRate::Rate96k) && map_rate_family == kMapRate48kOnly) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    map_rate_family_.store(map_rate_family);
    esp_err_t err = loader_fn(ctx);
    if (err == ESP_OK && pre_apply_fn != nullptr) pre_apply_fn(pre_apply_ctx);
    if (err == ESP_OK && post_apply_cb_ != nullptr) post_apply_cb_(post_apply_ctx_);
    return err;
}
}  // namespace dsproamp::audio

// ---------------------------------------------------------------------------------------------
// Boucle de commandes
// ---------------------------------------------------------------------------------------------
struct Board {
    dsp::Adau1701Dsp dsp;
    amp::Tas5760mAmp amps;
    cfg::ConfigManager config;
    audio::AudioManager audio;
    dspmap::DspMapService maps;
};

static void emit_line(const char *line, void *) {
    const size_t n = std::strlen(line);
    std::fputs(line, stdout);
    if (n == 0 || line[n - 1] != '\n') std::fputc('\n', stdout);
}

static std::unique_ptr<Board> boot(audio::SampleRate rate) {
    auto b = std::make_unique<Board>();
    b->dsp.probe();
    b->audio.attach_devices(&b->dsp, &b->amps, nullptr, &b->config);
    b->audio.select_sample_rate(rate, true);
    esp_err_t err = b->maps.init(&b->dsp, &b->amps, &b->audio, &b->config);
    if (err == ESP_OK) err = b->maps.load_at_boot();
    std::printf("SIM:BOOT,%s\n", esp_err_to_name(err));
    std::fflush(stdout);  // sortie vers un tube : tamponnée
    return b;
}

int main() {
    std::memset(g_flash, 0xFF, sizeof(g_flash));
    audio::SampleRate rate = audio::SampleRate::Rate48k;
    auto board = boot(rate);
    static char line[8192];
    static char reply[1024];
    while (std::fgets(line, sizeof(line), stdin) != nullptr) {
        line[std::strcspn(line, "\r\n")] = '\0';
        if (line[0] == '\0') continue;
        if (std::strncmp(line, "SIM:REBOOT", 10) == 0) {
            board.reset();
            board = boot(rate);
        } else if (std::strncmp(line, "SIM:STATS", 9) == 0) {
            std::printf("SIM:STATS,%lu,%lu,%lu\n", g_nor_violations, g_erase_count, g_write_bytes);
        } else if (std::strncmp(line, "SIM:RATE,", 9) == 0) {
            const int r = std::atoi(line + 9);
            rate = (r == 96) ? audio::SampleRate::Rate96k : (r == 88) ? audio::SampleRate::Rate88k2
                 : (r == 44) ? audio::SampleRate::Rate44k1 : audio::SampleRate::Rate48k;
            board->audio.select_sample_rate(rate, false);
            std::printf("SIM:RATE,%d\n", r);
        } else if (std::strncmp(line, "SIM:LOG,", 8) == 0) {
            g_sim_log = std::atoi(line + 8);
            std::printf("SIM:LOG,%d\n", g_sim_log);
        } else if (std::strncmp(line, "SIM:TICK,", 9) == 0) {
            g_now_us += static_cast<int64_t>(std::atoi(line + 9)) * 1000;
            board->maps.poll(g_now_us / 1000);
            std::printf("SIM:TICK\n");
        } else if (std::strncmp(line, "CTRL:", 5) == 0) {
            board->maps.handle_ctrl(line, emit_line, nullptr);
        } else {
            reply[0] = '\0';
            board->maps.handle_command(line, reply, sizeof(reply));
            emit_line(reply, nullptr);
        }
        std::fflush(stdout);
    }
    return 0;
}
