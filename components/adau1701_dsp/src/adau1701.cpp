#include "adau1701.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include "board_pins.hpp"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "i2c_bus.hpp"

namespace dsproamp::dsp {

namespace {
constexpr const char *kTag = "adau1701_dsp";

uint16_t read_le16(const uint8_t *p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

uint32_t read_le32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

/** Contrôle structurel minimal (le CRC complet est vérifié par dsp_map au démarrage). */
bool ddmp_structure_ok(const uint8_t *buf, size_t total_len) {
    if (buf == nullptr || total_len <= 64 || total_len > 32768) {
        return false;
    }
    if (std::memcmp(buf, "DDMP", 4) != 0) {
        return false;
    }
    const uint16_t version = read_le16(buf + 4);
    const uint16_t header_size = read_le16(buf + 6);
    const uint32_t payload_len = read_le32(buf + 8);
    return version >= 1 && version <= 2 && header_size == 64 &&
           static_cast<size_t>(header_size) + static_cast<size_t>(payload_len) == total_len;
}

constexpr uint8_t kRecWrite = 1;
constexpr uint8_t kRecDelay = 2;
constexpr uint8_t kRecRole = 3;
constexpr uint8_t kRecMeta = 4;
constexpr uint8_t kRecDesign = 5;
}  // namespace

// Map d'usine DDMP v2 (src/builtin_map_data.cpp, généré par tools/gen_builtin_map.py)
extern const uint8_t kBuiltinMapBytes[];
extern const size_t kBuiltinMapLen;

const uint8_t *builtin_map_data() {
    return kBuiltinMapBytes;
}

size_t builtin_map_size() {
    return kBuiltinMapLen;
}

const uint8_t kDspCoreConfig[2][HARDWARE_CONF_SIZE] = {
    {0x00, 0x1C, 0x08, 0x18, 0x00, 0x08, 0x44, 0x44, 0x44, 0x44, 0x44, 0x44,
     0x00, 0x00, 0x00, 0x00, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01},
    {0x00, 0x1D, 0x08, 0x1A, 0x80, 0x08, 0x44, 0x44, 0x44, 0x44, 0x44, 0x44,
     0x00, 0x00, 0x00, 0x00, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01},
};

Adau1701Dsp::Adau1701Dsp() {
    use_builtin_roles_unlocked();
}

Adau1701Dsp::~Adau1701Dsp() {
    if (dsp_mutex_ != nullptr) {
        vSemaphoreDelete(dsp_mutex_);
        dsp_mutex_ = nullptr;
    }
}

bool Adau1701Dsp::lock_dsp() const {
    if (dsp_mutex_ == nullptr) {
        return false;
    }
    return xSemaphoreTake(dsp_mutex_, portMAX_DELAY) == pdTRUE;
}

void Adau1701Dsp::unlock_dsp() const {
    if (dsp_mutex_ != nullptr) {
        xSemaphoreGive(dsp_mutex_);
    }
}

void Adau1701Dsp::set_role_table_unlocked(const RoleEntry *roles, size_t count) {
    role_count_ = 0;
    missing_logged_mask_ = 0;
    missing_high_logged_ = false;
    if (roles == nullptr || count == 0) {
        return;
    }
    const size_t n = std::min(count, kMaxRoles);
    if (count > kMaxRoles) {
        ESP_LOGW(kTag, "Table de roles tronquee (%u -> %u)",
                 static_cast<unsigned>(count), static_cast<unsigned>(kMaxRoles));
    }
    std::memcpy(roles_, roles, n * sizeof(RoleEntry));
    role_count_ = n;
}

void Adau1701Dsp::install_roles_from_ddmp_unlocked(const uint8_t *ddmp_buf, size_t total_len) {
    RoleEntry roles[kMaxRoles]{};
    size_t n = 0;
    size_t pos = 64;
    while (pos + 6 <= total_len) {
        const uint8_t rec_type = ddmp_buf[pos + 0];
        const uint16_t addr = read_le16(ddmp_buf + pos + 2);
        const uint16_t rec_len = read_le16(ddmp_buf + pos + 4);
        pos += 6;
        if (pos + rec_len > total_len) {
            break;
        }
        if (rec_type == kRecRole && (rec_len == 4 || rec_len == 6) && n < kMaxRoles) {
            roles[n].role_id = read_le16(ddmp_buf + pos);
            roles[n].addr = addr;
            roles[n].word_count = read_le16(ddmp_buf + pos + 2);
            roles[n].limit = (rec_len == 6) ? read_le16(ddmp_buf + pos + 4) : 0;
            ++n;
        }
        pos += rec_len;
    }
    set_role_table_unlocked(roles, n);
}

void Adau1701Dsp::use_builtin_roles_unlocked() {
    if (ddmp_structure_ok(builtin_map_data(), builtin_map_size())) {
        install_roles_from_ddmp_unlocked(builtin_map_data(), builtin_map_size());
        return;
    }
    use_legacy_builtin_roles_unlocked();
}

void Adau1701Dsp::use_legacy_builtin_roles_unlocked() {
    RoleEntry builtin[24]{};
    size_t idx = 0;

    for (uint16_t band = 1; band <= kNumUserEqBands; ++band) {
        builtin[idx++] = {
            band,
            static_cast<uint16_t>(MOD_MIDEQ1_ALG0_STAGE0_B0_ADDR + 5U * (band - 1U)),
            5,
            0,
        };
    }
    builtin[idx++] = {13, MOD_PASSE_BAS_ANALOG_ALG0_STAGE0_B0_ADDR, 5, 0};
    builtin[idx++] = {14, MOD_PASSE_HAUT_ANALOG_ALG0_STAGE0_B0_ADDR, 5, 0};
    builtin[idx++] = {15, MOD_PASSE_BAS_2_ALG0_STAGE0_B0_ADDR, 5, 0};
    builtin[idx++] = {16, MOD_PASSE_HAUT_2_ALG0_STAGE0_B0_ADDR, 5, 0};
    builtin[idx++] = {17, MOD_PASSE_BAS_ALG0_STAGE0_B0_ADDR, 5, 0};
    builtin[idx++] = {18, MOD_PASSE_HAUT_ALG0_STAGE0_B0_ADDR, 5, 0};

    builtin[idx++] = {role_id::kDelay1, MOD_DELAY1_DELAYAMT_ADDR, 1, 280};
    builtin[idx++] = {role_id::kDelay2, MOD_DELAY1_2_DELAYAMT_ADDR, 1, 300};
    builtin[idx++] = {role_id::kDelay3, MOD_DELAY1_3_DELAYAMT_ADDR, 1, 300};
    builtin[idx++] = {role_id::kSourceMux, MOD_NX2_1_STEREOSWSLEW_ADDR, 1, 0};
    builtin[idx++] = {role_id::kVolAnalogL, MOD_VOL_AANALOGL_GAIN1940ALGNS1_ADDR, 1, 0};
    builtin[idx++] = {role_id::kVolAnalogR, MOD_VOL_AANALOGR_GAIN1940ALGNS2_ADDR, 1, 0};

    set_role_table_unlocked(builtin, idx);
}

void Adau1701Dsp::set_role_table(const RoleEntry *roles, size_t count) {
    const bool locked = lock_dsp();
    set_role_table_unlocked(roles, count);
    if (locked) {
        unlock_dsp();
    }
}

void Adau1701Dsp::install_roles_from_ddmp(const uint8_t *ddmp_buf, size_t total_len) {
    const bool locked = lock_dsp();
    install_roles_from_ddmp_unlocked(ddmp_buf, total_len);
    if (locked) {
        unlock_dsp();
    }
}

void Adau1701Dsp::use_builtin_roles() {
    const bool locked = lock_dsp();
    use_builtin_roles_unlocked();
    if (locked) {
        unlock_dsp();
    }
}

bool Adau1701Dsp::find_role_unlocked(uint16_t rid, uint16_t *out_addr, uint16_t *out_words) const {
    for (size_t i = 0; i < role_count_; ++i) {
        if (roles_[i].role_id == rid) {
            if (out_addr != nullptr) {
                *out_addr = roles_[i].addr;
            }
            if (out_words != nullptr) {
                *out_words = roles_[i].word_count;
            }
            return true;
        }
    }
    return false;
}

bool Adau1701Dsp::role_addr(uint16_t rid, uint16_t *out_addr, uint16_t *out_words) const {
    const bool locked = lock_dsp();
    const bool found = find_role_unlocked(rid, out_addr, out_words);
    if (locked) {
        unlock_dsp();
    }
    return found;
}

size_t Adau1701Dsp::role_count() const {
    const bool locked = lock_dsp();
    const size_t n = role_count_;
    if (locked) {
        unlock_dsp();
    }
    return n;
}

bool Adau1701Dsp::resolve_role_or_log_unlocked(uint16_t rid, uint16_t min_words,
                                               uint16_t &out_addr) {
    uint16_t addr = 0;
    uint16_t words = 0;
    if (find_role_unlocked(rid, &addr, &words) && words >= min_words) {
        out_addr = addr;
        return true;
    }

    bool already_logged = false;
    if (rid < 64) {
        const uint64_t bit = (uint64_t{1} << rid);
        already_logged = (missing_logged_mask_ & bit) != 0;
        missing_logged_mask_ |= bit;
    } else {
        already_logged = missing_high_logged_;
        missing_high_logged_ = true;
    }
    if (!already_logged) {
        ESP_LOGW(kTag, "Role DSP %u absent (ou word_count < %u) dans la map active — ignore",
                 static_cast<unsigned>(rid), static_cast<unsigned>(min_words));
    }
    return false;
}

uint16_t Adau1701Dsp::eq_band_to_addr(uint8_t band_index) {
    if (band_index < 1 || band_index >= kNumEqBands) {
        return 0xFFFFU;
    }
    uint16_t addr = 0xFFFFU;
    if (!resolve_role_or_log_unlocked(static_cast<uint16_t>(band_index), 5, addr)) {
        return 0xFFFFU;
    }
    return addr;
}

esp_err_t Adau1701Dsp::init() {
    if (dsp_mutex_ == nullptr) {
        dsp_mutex_ = xSemaphoreCreateMutex();
        if (dsp_mutex_ == nullptr) {
            return ESP_ERR_NO_MEM;
        }
    }

    auto &bus = hal::i2c0();
    if (!bus.is_initialized()) {
        return ESP_ERR_INVALID_STATE;
    }

    if (i2c_dev_ == nullptr) {
        esp_err_t err = bus.add_device(pins::kAddrAdau1701, pins::kI2c0FreqHz, &i2c_dev_);
        if (err != ESP_OK) {
            return err;
        }
    }

    return probe();
}

esp_err_t Adau1701Dsp::probe() {
    auto &bus = hal::i2c0();
    if (!bus.is_initialized()) {
        return ESP_ERR_INVALID_STATE;
    }
    present_ = (bus.probe(pins::kAddrAdau1701, 25) == ESP_OK);
    ESP_LOGI(kTag, "ADAU1701 (0x%02X) : %s", pins::kAddrAdau1701,
             present_ ? "detecte" : "absent");
    return ESP_OK;
}

esp_err_t Adau1701Dsp::deinit() {
    if (i2c_dev_ != nullptr) {
        hal::i2c0().remove_device(i2c_dev_);
        i2c_dev_ = nullptr;
    }
    present_ = false;
    return ESP_OK;
}

esp_err_t Adau1701Dsp::write_register_unlocked(uint16_t reg_addr, const uint8_t *data, size_t len) {
    if (!present_ || i2c_dev_ == nullptr) {
        return ESP_ERR_NOT_FOUND;
    }
    if (data == nullptr || len == 0 || len > 32) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t buf[34];
    buf[0] = static_cast<uint8_t>((reg_addr >> 8) & 0xFFU);
    buf[1] = static_cast<uint8_t>(reg_addr & 0xFFU);
    std::memcpy(&buf[2], data, len);
    return hal::i2c0().transmit(i2c_dev_, buf, 2 + len, 100);
}

esp_err_t Adau1701Dsp::read_register_unlocked(uint16_t reg_addr, uint8_t *data, size_t len) {
    if (!present_ || i2c_dev_ == nullptr) {
        return ESP_ERR_NOT_FOUND;
    }
    if (data == nullptr || len == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    const uint8_t addr_buf[2] = {
        static_cast<uint8_t>((reg_addr >> 8) & 0xFFU),
        static_cast<uint8_t>(reg_addr & 0xFFU),
    };
    return hal::i2c0().transmit_receive(i2c_dev_, addr_buf, sizeof(addr_buf), data, len, 100);
}

esp_err_t Adau1701Dsp::write_register(uint16_t reg_addr, const uint8_t *data, size_t len) {
    const bool locked = lock_dsp();
    esp_err_t err = write_register_unlocked(reg_addr, data, len);
    if (locked) {
        unlock_dsp();
    }
    return err;
}

esp_err_t Adau1701Dsp::read_register(uint16_t reg_addr, uint8_t *data, size_t len) {
    const bool locked = lock_dsp();
    esp_err_t err = read_register_unlocked(reg_addr, data, len);
    if (locked) {
        unlock_dsp();
    }
    return err;
}

esp_err_t Adau1701Dsp::write_register_block_unlocked(uint16_t start_addr, const uint8_t *data,
                                                     size_t total_bytes, uint8_t word_size) {
    if (!present_ || i2c_dev_ == nullptr) {
        return ESP_ERR_NOT_FOUND;
    }
    if (data == nullptr || total_bytes == 0 || word_size == 0 || word_size > 8 ||
        (total_bytes % word_size) != 0) {
        return ESP_ERR_INVALID_ARG;
    }

    uint16_t addr = start_addr;
    size_t offset = 0;
    uint8_t tx_buf[10];

    while (offset < total_bytes) {
        tx_buf[0] = static_cast<uint8_t>((addr >> 8) & 0xFFU);
        tx_buf[1] = static_cast<uint8_t>(addr & 0xFFU);
        std::memcpy(&tx_buf[2], &data[offset], word_size);

        esp_err_t err = hal::i2c0().transmit(i2c_dev_, tx_buf, 2U + word_size, 100);
        if (err != ESP_OK) {
            ESP_LOGE(kTag, "Echec ecriture bloc DSP @0x%04X (offset=%u): %s",
                     addr, static_cast<unsigned>(offset), esp_err_to_name(err));
            return err;
        }
        offset += word_size;
        ++addr;
    }
    return ESP_OK;
}

esp_err_t Adau1701Dsp::write_raw_transaction_unlocked(uint16_t addr, const uint8_t *data,
                                                      uint16_t len, uint8_t word_size) {
    if (!present_ || i2c_dev_ == nullptr) {
        return ESP_ERR_NOT_FOUND;
    }
    if (data == nullptr || len == 0 || word_size == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (len == word_size) {
        if (len > 32) {
            return ESP_ERR_INVALID_ARG;
        }
        return write_register_unlocked(addr, data, len);
    }
    if (len > word_size && word_size <= 8 && (len % word_size) == 0) {
        return write_register_block_unlocked(addr, data, len, word_size);
    }
    return ESP_ERR_INVALID_ARG;
}

esp_err_t Adau1701Dsp::write_raw_transaction(uint16_t addr, const uint8_t *data,
                                             uint16_t len, uint8_t word_size) {
    const bool locked = lock_dsp();
    esp_err_t err = write_raw_transaction_unlocked(addr, data, len, word_size);
    if (locked) {
        unlock_dsp();
    }
    return err;
}

esp_err_t Adau1701Dsp::load_program() {
    if (ddmp_structure_ok(builtin_map_data(), builtin_map_size())) {
        ESP_LOGI(kTag, "Chargement map d'usine DDMP embarquee (%u o)...",
                 static_cast<unsigned>(builtin_map_size()));
        esp_err_t err = load_ddmp_buffer(builtin_map_data(), builtin_map_size());
        if (err == ESP_OK) {
            return ESP_OK;
        }
        ESP_LOGW(kTag, "Map d'usine DDMP refusee (%s) - repli sur l'image SigmaStudio",
                 esp_err_to_name(err));
    }

    const bool locked = lock_dsp();
    esp_err_t err = load_legacy_program_unlocked();
    if (locked) {
        unlock_dsp();
    }
    return err;
}

esp_err_t Adau1701Dsp::load_legacy_program_unlocked() {
    if (!present_) {
        return ESP_ERR_NOT_FOUND;
    }

    ESP_LOGI(kTag, "Chargement programme ADAU1701 usine (prog=%u o, param=%u o)...",
             static_cast<unsigned>(PROGRAM_SIZE), static_cast<unsigned>(PARAMETER_SIZE));

    esp_err_t err = write_register_unlocked(CORE_REGISTER_R0_ADDR, DSP_core_register_R0_data,
                                            CORE_REGISTER_R0_SIZE);
    if (err == ESP_OK) {
        err = write_register_block_unlocked(PROGRAM_ADDR, DSP_program_data,
                                            PROGRAM_SIZE, PROGRAM_REGSIZE);
    }
    if (err == ESP_OK) {
        err = write_register_block_unlocked(PARAMETER_ADDR, DSP_parameter_data,
                                            PARAMETER_SIZE, PARAMETER_REGSIZE);
    }
    if (err == ESP_OK) {
        err = write_register_unlocked(HARDWARE_CONF_ADDR, DSP_hardware_conf_data,
                                      HARDWARE_CONF_SIZE);
    }
    if (err == ESP_OK) {
        err = write_register_unlocked(CORE_REGISTER_R4_ADDR, DSP_core_register_R4_data,
                                      CORE_REGISTER_R4_SIZE);
    }

    if (err == ESP_OK) {
        use_legacy_builtin_roles_unlocked();
        for (size_t i = 0; i < kParamRamWords && 4 * i + 3 < PARAMETER_SIZE; ++i) {
            const uint8_t *p = DSP_parameter_data + 4 * i;
            param_shadow_[i] = static_cast<int32_t>((static_cast<uint32_t>(p[0]) << 24) |
                                                    (static_cast<uint32_t>(p[1]) << 16) |
                                                    (static_cast<uint32_t>(p[2]) << 8) |
                                                    static_cast<uint32_t>(p[3]));
        }
        vTaskDelay(pdMS_TO_TICKS(10));

        uint8_t core[2] = {};
        err = read_register_unlocked(kCoreRegAddr, core, sizeof(core));
        if (err == ESP_OK) {
            ESP_LOGI(kTag, "ADAU1701 usine charge | CoreRegister=0x%02X%02X", core[0], core[1]);
        }
    }
    return err;
}

void Adau1701Dsp::read_param_shadow(uint16_t start_addr, int32_t *out_words, size_t count) const {
    if (out_words == nullptr) {
        return;
    }
    const bool locked = lock_dsp();
    for (size_t i = 0; i < count; ++i) {
        const size_t a = static_cast<size_t>(start_addr) + i;
        out_words[i] = (a < kParamRamWords) ? param_shadow_[a] : 0;
    }
    if (locked) {
        unlock_dsp();
    }
}

size_t Adau1701Dsp::copy_roles(RoleEntry *out, size_t max_count) const {
    if (out == nullptr) {
        return 0;
    }
    const bool locked = lock_dsp();
    const size_t n = std::min(role_count_, max_count);
    std::memcpy(out, roles_, n * sizeof(RoleEntry));
    if (locked) {
        unlock_dsp();
    }
    return n;
}

esp_err_t Adau1701Dsp::load_ddmp_buffer(const uint8_t *ddmp_buf, size_t total_len) {
    // Toute la map est vérifiée avant d'écrire au DSP : un refus ne laisse pas un programme partiel
    const DdmpCheck check = check_ddmp_records(ddmp_buf, total_len);
    if (check != DdmpCheck::Ok) {
        ESP_LOGE(kTag, "Map DDMP refusee avant chargement (code %u)", static_cast<unsigned>(check));
        return ESP_ERR_INVALID_ARG;
    }
    const uint16_t header_size = read_le16(ddmp_buf + 4 + 2);

    const bool locked = lock_dsp();
    if (!present_) {
        if (locked) {
            unlock_dsp();
        }
        return ESP_ERR_NOT_FOUND;
    }

    RoleEntry new_roles[kMaxRoles]{};
    size_t new_role_count = 0;

    size_t pos = header_size;
    esp_err_t err = ESP_OK;

    while (pos < total_len) {
        if (pos + 6 > total_len) {
            err = ESP_ERR_INVALID_ARG;
            break;
        }
        const uint8_t rec_type = ddmp_buf[pos + 0];
        const uint8_t word_size = ddmp_buf[pos + 1];
        const uint16_t addr = read_le16(ddmp_buf + pos + 2);
        const uint16_t rec_len = read_le16(ddmp_buf + pos + 4);
        pos += 6;
        if (pos + rec_len > total_len) {
            err = ESP_ERR_INVALID_ARG;
            break;
        }
        const uint8_t *rec_data = ddmp_buf + pos;

        if (rec_type == kRecWrite) {  // WRITE
            err = write_raw_transaction_unlocked(addr, rec_data, rec_len, word_size);
            if (err != ESP_OK) {
                break;
            }
            // Mise à jour de la copie Parameter RAM (bloc mot par mot de 4 octets)
            if (addr < kParamRamWords && word_size == 4) {
                const size_t n_words = rec_len / 4U;
                for (size_t i = 0; i < n_words && addr + i < kParamRamWords; ++i) {
                    const uint8_t *p = rec_data + 4 * i;
                    param_shadow_[addr + i] = static_cast<int32_t>((static_cast<uint32_t>(p[0]) << 24) |
                                                                   (static_cast<uint32_t>(p[1]) << 16) |
                                                                   (static_cast<uint32_t>(p[2]) << 8) |
                                                                   static_cast<uint32_t>(p[3]));
                }
            }
        } else if (rec_type == kRecMeta || rec_type == kRecDesign || rec_type == kDdmpRecHmi ||
                   rec_type == kDdmpRecCtrl) {
            // Métadonnées, schéma, écran (HMI) et contrôles (CTRL) : lus par le service des maps
            // et les applis, rien à écrire au DSP
        } else if (rec_type == kRecDelay) {  // DELAY
            if (word_size != 0 || rec_len != 2) {
                err = ESP_ERR_INVALID_ARG;
                break;
            }
            const uint16_t ms = read_le16(rec_data);
            if (ms > 0) {
                vTaskDelay(pdMS_TO_TICKS(ms));
            }
        } else if (rec_type == kRecRole) {  // ROLE (v1 : 4 octets, v2 : 6 octets avec limite)
            if (word_size != 0 || (rec_len != 4 && rec_len != 6) || addr > 0x03FFU) {
                err = ESP_ERR_INVALID_ARG;
                break;
            }
            const uint16_t rid = read_le16(rec_data);
            const uint16_t wcount = read_le16(rec_data + 2);
            const uint16_t limit = (rec_len == 6) ? read_le16(rec_data + 4) : 0;
            if (new_role_count < kMaxRoles) {
                new_roles[new_role_count++] = {rid, addr, wcount, limit};
            }
        } else {
            err = ESP_ERR_INVALID_ARG;
            break;
        }

        pos += rec_len;
    }

    if (err == ESP_OK) {
        set_role_table_unlocked(new_roles, new_role_count);
        vTaskDelay(pdMS_TO_TICKS(10));

        uint8_t core[2] = {};
        err = read_register_unlocked(kCoreRegAddr, core, sizeof(core));
        if (err == ESP_OK) {
            ESP_LOGI(kTag, "DDMP charge (%u o, %u roles) | CoreRegister=0x%02X%02X",
                     static_cast<unsigned>(total_len),
                     static_cast<unsigned>(new_role_count),
                     core[0], core[1]);
        }
    }

    if (locked) {
        unlock_dsp();
    }
    return err;
}

esp_err_t Adau1701Dsp::safeload_write_unlocked(uint16_t start_param_addr, const int32_t *words_5_23,
                                               size_t count) {
    if (!present_) {
        return ESP_ERR_NOT_FOUND;
    }
    if (words_5_23 == nullptr || count == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    size_t idx = 0;
    while (idx < count) {
        const size_t batch = std::min<size_t>(5, count - idx);
        for (size_t slot = 0; slot < batch; ++slot) {
            const uint16_t param_addr = static_cast<uint16_t>(start_param_addr + idx + slot);
            const uint8_t addr_bytes[2] = {
                static_cast<uint8_t>((param_addr >> 8) & 0xFFU),
                static_cast<uint8_t>(param_addr & 0xFFU),
            };
            esp_err_t err = write_register_unlocked(
                static_cast<uint16_t>(kSafeloadAddrBase + slot),
                addr_bytes, sizeof(addr_bytes));
            if (err != ESP_OK) {
                return err;
            }

            const uint32_t word_u32 = static_cast<uint32_t>(words_5_23[idx + slot]);
            const uint8_t data_bytes[5] = {
                0x00,
                static_cast<uint8_t>((word_u32 >> 24) & 0xFFU),
                static_cast<uint8_t>((word_u32 >> 16) & 0xFFU),
                static_cast<uint8_t>((word_u32 >> 8) & 0xFFU),
                static_cast<uint8_t>(word_u32 & 0xFFU),
            };
            err = write_register_unlocked(
                static_cast<uint16_t>(kSafeloadDataBase + slot),
                data_bytes, sizeof(data_bytes));
            if (err != ESP_OK) {
                return err;
            }
            if (param_addr < kParamRamWords) {
                param_shadow_[param_addr] = words_5_23[idx + slot];
            }
        }

        // Lecture impérative de CoreRegister avant de positionner le bit IST (0x20)
        // pour préserver ADM, DAM, CR et SR[1:0] (mode double-speed 88.2/96 kHz).
        uint8_t core[2] = {};
        esp_err_t err = read_register_unlocked(kCoreRegAddr, core, sizeof(core));
        if (err != ESP_OK) {
            return err;
        }
        core[1] |= kCoreRegIstMask;
        err = write_register_unlocked(kCoreRegAddr, core, sizeof(core));
        if (err != ESP_OK) {
            return err;
        }

        // Laisser au moins une période d'échantillonnage (~21 us @ 48 kHz) pour le transfert DSP
        esp_rom_delay_us(50);
        idx += batch;
    }

    return ESP_OK;
}

esp_err_t Adau1701Dsp::safeload_write(uint16_t start_param_addr, const int32_t *words_5_23,
                                      size_t count) {
    const bool locked = lock_dsp();
    esp_err_t err = safeload_write_unlocked(start_param_addr, words_5_23, count);
    if (locked) {
        unlock_dsp();
    }
    return err;
}

esp_err_t Adau1701Dsp::set_double_speed(bool double_speed) {
    // Limitation connue : réécrit les 24 octets complets de kDspCoreConfig d'usine
    // (0x081C..0x0833), écrasant un éventuel hw_config personnalisé lors d'une bascule fs.
    const bool locked = lock_dsp();
    esp_err_t err = ESP_ERR_NOT_FOUND;
    if (present_) {
        const uint8_t *cfg = kDspCoreConfig[double_speed ? 1 : 0];
        err = write_register_unlocked(HARDWARE_CONF_ADDR, cfg, HARDWARE_CONF_SIZE);
    }
    if (locked) {
        unlock_dsp();
    }
    return err;
}

esp_err_t Adau1701Dsp::set_mux(uint16_t param_addr, uint8_t input_index) {
    const int32_t val = static_cast<int32_t>(input_index);
    return safeload_write(param_addr, &val, 1);
}

esp_err_t Adau1701Dsp::set_source_mux(uint8_t input_index) {
    const int32_t val = static_cast<int32_t>(input_index);
    const bool locked = lock_dsp();
    esp_err_t err = ESP_ERR_NOT_SUPPORTED;
    uint16_t addr = 0;
    if (resolve_role_or_log_unlocked(role_id::kSourceMux, 1, addr)) {
        err = safeload_write_unlocked(addr, &val, 1);
    }
    if (locked) {
        unlock_dsp();
    }
    return err;
}

esp_err_t Adau1701Dsp::apply_eq_band(uint8_t band_index, const EqBandConfig &band) {
    if (band_index == 0) {
        return ESP_OK;
    }
    if (band_index >= kNumEqBands) {
        return ESP_ERR_INVALID_ARG;
    }

    const BiquadCoeffs coeffs = compute_biquad(band, fs_hz_);
    const int32_t words[5] = {
        float_to_5_23(coeffs.b0),
        float_to_5_23(coeffs.b1),
        float_to_5_23(coeffs.b2),
        float_to_5_23(coeffs.a1),
        float_to_5_23(coeffs.a2),
    };

    const bool locked = lock_dsp();
    esp_err_t err = ESP_ERR_NOT_SUPPORTED;
    const uint16_t addr = eq_band_to_addr(band_index);
    if (addr != 0xFFFFU) {
        err = safeload_write_unlocked(addr, words, 5);
    }
    if (locked) {
        unlock_dsp();
    }
    return err;
}

esp_err_t Adau1701Dsp::set_delay_ms(uint8_t delay_cell, float delay_ms) {
    if (delay_cell < 1 || delay_cell > 3) {
        return ESP_ERR_INVALID_ARG;
    }
    const uint16_t rid = static_cast<uint16_t>(role_id::kDelay1 + (delay_cell - 1U));

    const double clamped_ms = std::clamp(static_cast<double>(delay_ms), 0.0, 280.0);
    int32_t ticks = delay_ms_to_ticks(clamped_ms, static_cast<double>(fs_hz_));

    const bool locked = lock_dsp();
    esp_err_t err = ESP_ERR_NOT_SUPPORTED;
    uint16_t addr = 0;
    if (resolve_role_or_log_unlocked(rid, 1, addr)) {
        // Ne jamais dépasser le tampon réellement alloué au bloc délai de la map active
        for (size_t i = 0; i < role_count_; ++i) {
            if (roles_[i].role_id == rid && roles_[i].limit > 0) {
                ticks = std::min<int32_t>(ticks, static_cast<int32_t>(roles_[i].limit));
                break;
            }
        }
        err = safeload_write_unlocked(addr, &ticks, 1);
    }
    if (locked) {
        unlock_dsp();
    }
    return err;
}

esp_err_t Adau1701Dsp::set_analog_volume_db(uint8_t channel_mask, float gain_db) {
    if ((channel_mask & 0x03U) == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    const float clamped_db = std::clamp(gain_db, -80.0f, 24.0f);
    const int32_t word = db_to_5_23(static_cast<double>(clamped_db));

    const bool locked = lock_dsp();

    // Chaque voie est traitée indépendamment : une map qui ne porte qu'un des deux rôles
    // (48 ou 49) doit quand même recevoir le volume de l'autre voie.
    // Résultat : ESP_OK si au moins une voie demandée a été écrite et aucune n'a échoué
    // en I2C ; ESP_ERR_NOT_SUPPORTED si aucune voie demandée n'existe dans la map.
    esp_err_t io_err = ESP_OK;
    bool any_written = false;
    struct Chan {
        uint8_t bit;
        uint16_t rid;
        float *store_db;
        bool *store_has;
    };
    const Chan chans[2] = {
        {0x01U, role_id::kVolAnalogL, &analog_vol_l_db_, &has_analog_vol_l_},
        {0x02U, role_id::kVolAnalogR, &analog_vol_r_db_, &has_analog_vol_r_},
    };
    for (const Chan &c : chans) {
        if ((channel_mask & c.bit) == 0) {
            continue;
        }
        *c.store_db = clamped_db;
        *c.store_has = true;
        uint16_t addr = 0;
        if (!resolve_role_or_log_unlocked(c.rid, 1, addr)) {
            continue;
        }
        const esp_err_t e = safeload_write_unlocked(addr, &word, 1);
        if (e == ESP_OK) {
            any_written = true;
        } else if (io_err == ESP_OK) {
            io_err = e;
        }
    }
    const esp_err_t err = (io_err != ESP_OK) ? io_err : (any_written ? ESP_OK : ESP_ERR_NOT_SUPPORTED);

    if (locked) {
        unlock_dsp();
    }
    return err;
}

bool Adau1701Dsp::has_analog_volume(uint8_t channel) const {
    if (channel > 1) {
        return false;
    }
    return role_addr(channel == 0 ? role_id::kVolAnalogL : role_id::kVolAnalogR, nullptr, nullptr);
}

bool Adau1701Dsp::read_analog_volume_db(uint8_t channel, float *out_db) const {
    if (channel > 1 || out_db == nullptr) {
        return false;
    }
    const uint16_t rid = (channel == 0) ? role_id::kVolAnalogL : role_id::kVolAnalogR;
    const bool locked = lock_dsp();
    uint16_t addr = 0;
    const bool found = find_role_unlocked(rid, &addr, nullptr) && addr < kParamRamWords;
    int32_t word = found ? param_shadow_[addr] : 0;
    if (locked) {
        unlock_dsp();
    }
    if (!found) {
        return false;
    }
    // Mot 5.23 sur 28 bits (les maps le stockent masqué) : extension de signe depuis le bit 27
    word = static_cast<int32_t>(static_cast<uint32_t>(word) << 4) >> 4;
    const float lin = static_cast<float>(word) / 8388608.0f;
    *out_db = (lin > 1e-6f) ? std::clamp(20.0f * std::log10(lin), -80.0f, 24.0f) : -80.0f;
    return true;
}

bool Adau1701Dsp::has_master_volume() const {
    return role_addr(role_id::kVolMasterL, nullptr, nullptr) || role_addr(role_id::kVolMasterR, nullptr, nullptr);
}

esp_err_t Adau1701Dsp::set_master_volume_db(float left_db, float right_db) {
    const bool locked = lock_dsp();
    esp_err_t io_err = ESP_OK;
    bool any_written = false;
    const struct {
        uint16_t rid;
        float db;
    } chans[2] = {{role_id::kVolMasterL, left_db}, {role_id::kVolMasterR, right_db}};
    for (const auto &c : chans) {
        uint16_t addr = 0;
        if (!find_role_unlocked(c.rid, &addr, nullptr) || addr >= kParamRamWords) {
            continue;
        }
        // <= kMasterMuteDb (-120 dB) : mot nul (coupé)
        const int32_t word = db_to_5_23(static_cast<double>(std::min(c.db, 24.0f)));
        const esp_err_t e = safeload_write_unlocked(addr, &word, 1);
        if (e == ESP_OK) {
            any_written = true;
        } else if (io_err == ESP_OK) {
            io_err = e;
        }
    }
    if (locked) {
        unlock_dsp();
    }
    return (io_err != ESP_OK) ? io_err : (any_written ? ESP_OK : ESP_ERR_NOT_SUPPORTED);
}

esp_err_t Adau1701Dsp::reapply_analog_volume() {
    if (!has_analog_vol_l_ && !has_analog_vol_r_) {
        return ESP_OK;
    }
    esp_err_t err = ESP_OK;
    if (has_analog_vol_l_) {
        esp_err_t e = set_analog_volume_db(0x01U, analog_vol_l_db_);
        if (e != ESP_OK && e != ESP_ERR_NOT_SUPPORTED) {
            err = e;
        }
    }
    if (has_analog_vol_r_) {
        esp_err_t e = set_analog_volume_db(0x02U, analog_vol_r_db_);
        if (err == ESP_OK && e != ESP_OK && e != ESP_ERR_NOT_SUPPORTED) {
            err = e;
        }
    }
    return err;
}

}  // namespace dsproamp::dsp
