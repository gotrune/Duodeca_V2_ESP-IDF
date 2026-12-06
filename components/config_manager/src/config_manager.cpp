#include "config_manager.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <new>
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

namespace dsproamp::cfg {

namespace {
constexpr const char *kTag = "config_manager";
constexpr uint32_t kLazySaverStackBytes = 3584;

uint32_t float_to_u32(float v) {
    uint32_t u = 0;
    std::memcpy(&u, &v, sizeof(u));
    return u;
}

float u32_to_float(uint32_t u) {
    float v = 0.0f;
    std::memcpy(&v, &u, sizeof(v));
    return v;
}

bool is_eq_band_finite(const dsp::EqBandConfig &b) {
    return std::isfinite(b.freq) && std::isfinite(b.Q) && std::isfinite(b.S) &&
           std::isfinite(b.bandwidth) && std::isfinite(b.boost) && std::isfinite(b.gain);
}

bool has_flag(uint32_t mask, SaveMask flag) {
    return (mask & static_cast<uint32_t>(flag)) != 0;
}

/**
 * @brief Migrations du schéma NVS : chaque étape fait passer les clés de la version N à N+1 SANS
 *        perdre les réglages de l'utilisateur.
 *
 * RÈGLE : avant d'incrémenter kCurrentSchemaVersion, ajouter ici le `case` de l'ancienne version
 * (renommer / convertir les clés concernées). Une version sans migration connue est refusée
 * (ESP_ERR_NOT_SUPPORTED) : l'appelant retombe alors sur les valeurs usine.
 */
esp_err_t migrate_nvs_schema(nvs_handle_t handle, uint8_t from_version) {
    for (uint8_t v = from_version; v < kCurrentSchemaVersion; ++v) {
        switch (v) {
            // case 1: { /* v1 -> v2 : ex. nvs_get_blob("ancienne_cle") -> nvs_set_blob("nouvelle_cle") */ break; }
            default:
                ESP_LOGE(kTag, "Aucune migration NVS connue de la version %u vers %u",
                         static_cast<unsigned>(v), static_cast<unsigned>(v + 1));
                return ESP_ERR_NOT_SUPPORTED;
        }
    }
    esp_err_t err = nvs_set_u8(handle, nvs_keys::kSchemaVersion, kCurrentSchemaVersion);
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    return err;
}
}  // namespace

ConfigManager::~ConfigManager() {
    stop_lazy_saver_task();
    if (state_mutex_ != nullptr) {
        vSemaphoreDelete(state_mutex_);
        state_mutex_ = nullptr;
    }
}

bool ConfigManager::lock(uint32_t timeout_ms, const char *what) const {
    if (state_mutex_ == nullptr) {
        return true;  // avant init_nvs() : une seule tâche
    }
    if (xSemaphoreTake(state_mutex_, pdMS_TO_TICKS(timeout_ms)) == pdTRUE) {
        return true;
    }
    ESP_LOGE(kTag, "Verrou de configuration non obtenu en %lu ms (%s) : operation abandonnee",
             static_cast<unsigned long>(timeout_ms), what);
    return false;
}

void ConfigManager::unlock() const {
    if (state_mutex_ != nullptr) {
        xSemaphoreGive(state_mutex_);
    }
}

esp_err_t ConfigManager::init_nvs() {
    if (state_mutex_ == nullptr) {
        state_mutex_ = xSemaphoreCreateMutex();
        if (state_mutex_ == nullptr) {
            return ESP_ERR_NO_MEM;
        }
    }

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(kTag, "Partition NVS reinitialisee (%s)", esp_err_to_name(err));
        err = nvs_flash_erase();
        if (err == ESP_OK) {
            err = nvs_flash_init();
        }
    }

    if (err == ESP_OK) {
        nvs_ready_ = true;
        ESP_LOGI(kTag, "NVS initialise (namespace '%s')", kNvsNamespace);
    } else {
        ESP_LOGE(kTag, "Echec init NVS: %s", esp_err_to_name(err));
    }
    return err;
}

void ConfigManager::load_factory_defaults() {
    config_ = AppConfig{};
    config_.src = 1;        // Bluetooth
    config_.framerate = 1;  // 48 kHz
    config_.volume_general_db = -20.0f;
    config_.balance_db = 0.0f;
    config_.delays_ms[0] = 1.0f;
    config_.delays_ms[1] = 1.0f;
    config_.delays_ms[2] = 1.0f;

    std::snprintf(config_.bt_name, sizeof(config_.bt_name), "%.50s",
                  CONFIG_DSPROAMP_BT_DEFAULT_NAME);

    // Bandes utilisateur 0..12
    for (int i = 0; i < dsp::kNumUserEqBands + 1; ++i) {
        auto &b = config_.eq_bands[i];
        b.freq = static_cast<float>(100 * i * i);
        b.filter_type = dsp::FilterType::Peaking;
        b.Q = 0.707f;
        b.S = 0.707f;
        b.bandwidth = 2.0f;
        b.gain = 0.0f;
        b.boost = 0.0f;
        b.state = dsp::EqState::Off;
    }

    // Filtres crossover 13..18
    auto set_xover = [&](int idx, dsp::FilterType type, float freq_hz) {
        auto &b = config_.eq_bands[idx];
        b.filter_type = type;
        b.Q = 0.71f;
        b.S = 0.707f;
        b.bandwidth = 2.0f;
        b.freq = freq_hz;
        b.gain = 0.0f;
        b.boost = 0.0f;
        b.state = dsp::EqState::On;
    };

    set_xover(dsp::kNumEqBands - 1, dsp::FilterType::Highpass, 7000.0f);
    set_xover(dsp::kNumEqBands - 2, dsp::FilterType::Highpass, 7000.0f);
    set_xover(dsp::kNumEqBands - 3, dsp::FilterType::Lowpass, 6000.0f);
    set_xover(dsp::kNumEqBands - 4, dsp::FilterType::Lowpass, 6000.0f);
    set_xover(dsp::kNumEqBands - 5, dsp::FilterType::Highpass, 20.0f);
    set_xover(dsp::kNumEqBands - 6, dsp::FilterType::Lowpass, 20000.0f);

    // Registres par défaut des amplificateurs TAS5760M (AMP0 et AMP1)
    auto &amp0 = config_.amp_regs[0];
    amp0[static_cast<size_t>(amp::Register::PowerControl)] = amp::kDefaultRegisters::PowerControl;
    amp0[static_cast<size_t>(amp::Register::DigitalControl)] = amp::kDefaultRegisters::DigitalControl;
    amp0[static_cast<size_t>(amp::Register::VolumeCtrlCfg)] = amp::kDefaultRegisters::VolumeCtrlCfg;
    amp0[static_cast<size_t>(amp::Register::LeftVolCtrl)] = amp::kDefaultRegisters::LeftVolCtrl;
    amp0[static_cast<size_t>(amp::Register::RightVolCtrl)] = amp::kDefaultRegisters::RightVolCtrl;
    amp0[static_cast<size_t>(amp::Register::AnalogControl)] = amp::kDefaultRegisters::AnalogControl;
    amp0[static_cast<size_t>(amp::Register::Fault)] = amp::kDefaultRegisters::Fault;
    amp0[static_cast<size_t>(amp::Register::DigitalClipper1)] = amp::kDefaultRegisters::DigitalClipper1;
    amp0[static_cast<size_t>(amp::Register::DigitalClipper2)] = amp::kDefaultRegisters::DigitalClipper2;
    std::memcpy(config_.amp_regs[1], amp0, amp::kRegCount);

    config_.lcd = LcdConfig{120, 10000, 1};
    constexpr uint16_t kDefaultTouchCal[5] = {275, 3620, 264, 3532, 1};
    std::memcpy(config_.touch_cal.cal_data, kDefaultTouchCal, sizeof(kDefaultTouchCal));
}

esp_err_t ConfigManager::load_all() {
    AppConfig loaded{};
    if (state_mutex_ == nullptr || xSemaphoreTake(state_mutex_, pdMS_TO_TICKS(100)) == pdTRUE) {
        load_factory_defaults();
        loaded = config_;
        if (state_mutex_ != nullptr) {
            xSemaphoreGive(state_mutex_);
        }
    } else {
        return ESP_ERR_TIMEOUT;
    }

    if (!nvs_ready_) {
        return ESP_ERR_INVALID_STATE;
    }

    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(kNvsNamespace, NVS_READONLY, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        first_boot_applied_ = true;
        err = save_all_now();
        ESP_LOGI(kTag, "Premier demarrage NVS : valeurs usine persistees (BT='%s')",
                 loaded.bt_name);
        return err;
    }
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "Echec nvs_open lecture : %s", esp_err_to_name(err));
        return err;
    }

    uint8_t ver = 0;
    const esp_err_t ver_err = nvs_get_u8(handle, nvs_keys::kSchemaVersion, &ver);
    bool reset_to_factory = (ver_err != ESP_OK || ver == 0);
    bool handle_open = true;
    if (!reset_to_factory && ver < kCurrentSchemaVersion) {
        // Ancienne version : migration des clés, réglages de l'utilisateur conservés
        nvs_close(handle);
        handle_open = false;
        nvs_handle_t rw = 0;
        esp_err_t merr = nvs_open(kNvsNamespace, NVS_READWRITE, &rw);
        if (merr == ESP_OK) {
            merr = migrate_nvs_schema(rw, ver);
            nvs_close(rw);
        }
        if (merr == ESP_OK) {
            ESP_LOGI(kTag, "Schema NVS migre de la version %u a %u", static_cast<unsigned>(ver),
                     static_cast<unsigned>(kCurrentSchemaVersion));
            err = nvs_open(kNvsNamespace, NVS_READONLY, &handle);
            if (err != ESP_OK) {
                return err;
            }
            handle_open = true;
        } else {
            ESP_LOGE(kTag, "Migration NVS %u -> %u impossible (%s)", static_cast<unsigned>(ver),
                     static_cast<unsigned>(kCurrentSchemaVersion), esp_err_to_name(merr));
            reset_to_factory = true;
        }
    } else if (!reset_to_factory && ver > kCurrentSchemaVersion) {
        // Firmware plus ancien que les réglages : les clés connues sont lues, les autres ignorées
        ESP_LOGW(kTag, "Schema NVS %u plus recent que ce firmware (%u) : lecture des cles connues",
                 static_cast<unsigned>(ver), static_cast<unsigned>(kCurrentSchemaVersion));
    }
    if (reset_to_factory) {
        if (handle_open) {
            nvs_close(handle);
        }
        first_boot_applied_ = true;
        err = save_all_now();
        ESP_LOGI(kTag, "Premier demarrage NVS (schema=%u) : valeurs usine persistees",
                 static_cast<unsigned>(ver));
        return err;
    }

    uint32_t uval = 0;
    if (nvs_get_u32(handle, nvs_keys::kVolume, &uval) == ESP_OK) {
        const float vol = u32_to_float(uval);
        if (std::isfinite(vol)) {
            loaded.volume_general_db = std::clamp(vol, -103.5f, 24.0f);
        }
    }
    if (nvs_get_u32(handle, nvs_keys::kBalance, &uval) == ESP_OK) {
        const float bal = u32_to_float(uval);
        if (std::isfinite(bal)) {
            loaded.balance_db = std::clamp(bal, -24.0f, 24.0f);
        }
    }

    uint8_t u8val = 0;
    if (nvs_get_u8(handle, nvs_keys::kSource, &u8val) == ESP_OK && u8val <= 3) {
        loaded.src = u8val;
    }
    if (nvs_get_u8(handle, nvs_keys::kFramerate, &u8val) == ESP_OK && u8val <= 3) {
        loaded.framerate = u8val;
    }

    float delays_tmp[3] = {};
    size_t blob_sz = sizeof(delays_tmp);
    if (nvs_get_blob(handle, nvs_keys::kDelays, delays_tmp, &blob_sz) == ESP_OK &&
        blob_sz == sizeof(delays_tmp)) {
        for (size_t i = 0; i < 3; ++i) {
            if (std::isfinite(delays_tmp[i])) {
                loaded.delays_ms[i] = std::clamp(delays_tmp[i], 0.0f, 280.0f);
            }
        }
    }

    float avol_tmp[2] = {};
    blob_sz = sizeof(avol_tmp);
    if (nvs_get_blob(handle, nvs_keys::kAnalogVol, avol_tmp, &blob_sz) == ESP_OK &&
        blob_sz == sizeof(avol_tmp)) {
        for (size_t i = 0; i < 2; ++i) {
            // NaN conservé : « valeur de la map »
            loaded.analog_vol_db[i] = std::isfinite(avol_tmp[i])
                                          ? std::clamp(avol_tmp[i], kAnalogVolMinDb, kAnalogVolMaxDb)
                                          : avol_tmp[i];
        }
    }

    dsp::EqBandConfig eq_tmp[dsp::kNumEqBands]{};
    blob_sz = sizeof(eq_tmp);
    if (nvs_get_blob(handle, nvs_keys::kEqBands, eq_tmp, &blob_sz) == ESP_OK &&
        blob_sz == sizeof(eq_tmp)) {
        for (size_t i = 0; i < dsp::kNumEqBands; ++i) {
            auto &b = eq_tmp[i];
            if (!is_eq_band_finite(b)) {
                continue;
            }
            if (i >= 1) {
                b.freq = std::clamp(b.freq, 20.0f, 20000.0f);
            }
            b.Q = std::clamp(b.Q, 0.1f, 10.0f);
            b.S = std::clamp(b.S, 0.1f, 10.0f);
            b.bandwidth = std::clamp(b.bandwidth, 0.1f, 10.0f);
            b.boost = std::clamp(b.boost, -15.0f, 15.0f);
            b.gain = std::clamp(b.gain, -15.0f, 15.0f);
            if (static_cast<uint8_t>(b.filter_type) > 11) {
                b.filter_type = dsp::FilterType::Peaking;
            }
            if (static_cast<uint8_t>(b.phase) > 1) {
                b.phase = dsp::EqPhase::Deg0;
            }
            if (static_cast<uint8_t>(b.state) > 1) {
                b.state = dsp::EqState::Off;
            }
            loaded.eq_bands[i] = b;
        }
    }

    uint8_t regs_tmp[2][amp::kRegCount]{};
    blob_sz = sizeof(regs_tmp);
    if (nvs_get_blob(handle, nvs_keys::kAmpRegs, regs_tmp, &blob_sz) == ESP_OK &&
        blob_sz == sizeof(regs_tmp)) {
        std::memcpy(loaded.amp_regs, regs_tmp, sizeof(regs_tmp));
    }

    char bt_tmp[52] = {};
    size_t str_sz = sizeof(bt_tmp);
    if (nvs_get_str(handle, nvs_keys::kBtName, bt_tmp, &str_sz) == ESP_OK &&
        bt_tmp[0] != '\0') {
        const size_t n = std::strlen(bt_tmp);
        if (n >= 1 && n <= 50) {
            std::snprintf(loaded.bt_name, sizeof(loaded.bt_name), "%.50s", bt_tmp);
        }
    }

    uint8_t lcd_raw[4] = {};
    blob_sz = sizeof(lcd_raw);
    if (nvs_get_blob(handle, nvs_keys::kLcdCfg, lcd_raw, &blob_sz) == ESP_OK &&
        blob_sz == sizeof(lcd_raw)) {
        loaded.lcd.brightness = lcd_raw[0];
        const uint16_t to = static_cast<uint16_t>(lcd_raw[1]) |
                            (static_cast<uint16_t>(lcd_raw[2]) << 8);
        if (to >= 1000 && to <= 61000) {
            loaded.lcd.timeout_ms = to;
        }
        if (lcd_raw[3] <= 1) {
            loaded.lcd.theme_id = lcd_raw[3];
        }
    }

    uint16_t cal_tmp[5] = {};
    blob_sz = sizeof(cal_tmp);
    if (nvs_get_blob(handle, nvs_keys::kTouchCal, cal_tmp, &blob_sz) == ESP_OK &&
        blob_sz == sizeof(cal_tmp)) {
        if (cal_tmp[1] > 500 && cal_tmp[3] > 500) {
            std::memcpy(loaded.touch_cal.cal_data, cal_tmp, sizeof(cal_tmp));
        }
    }

    nvs_close(handle);

    if (state_mutex_ == nullptr || xSemaphoreTake(state_mutex_, pdMS_TO_TICKS(100)) == pdTRUE) {
        config_ = loaded;
        if (state_mutex_ != nullptr) {
            xSemaphoreGive(state_mutex_);
        }
    }
    clear_dirty();
    first_boot_applied_ = false;

    ESP_LOGI(kTag, "Config NVS chargee : Src=%u Fs=%u Vol=%.1f Bal=%.1f BT='%s' Theme=%u",
             static_cast<unsigned>(loaded.src),
             static_cast<unsigned>(loaded.framerate),
             static_cast<double>(loaded.volume_general_db),
             static_cast<double>(loaded.balance_db),
             loaded.bt_name,
             static_cast<unsigned>(loaded.lcd.theme_id));
    return ESP_OK;
}

void ConfigManager::mark_dirty(SaveMask mask) {
    const int64_t now_ms = esp_timer_get_time() / 1000;
    taskENTER_CRITICAL(&dirty_lock_);
    dirty_mask_ |= static_cast<uint32_t>(mask);
    last_modif_ms_ = now_ms;
    taskEXIT_CRITICAL(&dirty_lock_);
    if (change_cb_ != nullptr) {
        change_cb_(static_cast<uint32_t>(mask), change_cb_ctx_);
    }
}

void ConfigManager::clear_dirty() {
    taskENTER_CRITICAL(&dirty_lock_);
    dirty_mask_ = 0;
    taskEXIT_CRITICAL(&dirty_lock_);
}

uint32_t ConfigManager::pending_dirty_mask() const {
    taskENTER_CRITICAL(&dirty_lock_);
    const uint32_t m = dirty_mask_;
    taskEXIT_CRITICAL(&dirty_lock_);
    return m;
}

esp_err_t ConfigManager::flush_pending() {
    taskENTER_CRITICAL(&dirty_lock_);
    const uint32_t mask = dirty_mask_;
    dirty_mask_ = 0;
    taskEXIT_CRITICAL(&dirty_lock_);

    if (mask == 0) {
        return ESP_OK;
    }
    if (!nvs_ready_) {
        taskENTER_CRITICAL(&dirty_lock_);
        dirty_mask_ |= mask;
        taskEXIT_CRITICAL(&dirty_lock_);
        return ESP_ERR_INVALID_STATE;
    }

    AppConfig snap{};
    if (state_mutex_ == nullptr || xSemaphoreTake(state_mutex_, pdMS_TO_TICKS(100)) == pdTRUE) {
        snap = config_;
        if (state_mutex_ != nullptr) {
            xSemaphoreGive(state_mutex_);
        }
    } else {
        taskENTER_CRITICAL(&dirty_lock_);
        dirty_mask_ |= mask;
        taskEXIT_CRITICAL(&dirty_lock_);
        return ESP_ERR_TIMEOUT;
    }

    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(kNvsNamespace, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        taskENTER_CRITICAL(&dirty_lock_);
        dirty_mask_ |= mask;
        taskEXIT_CRITICAL(&dirty_lock_);
        ESP_LOGE(kTag, "Echec nvs_open ecriture : %s", esp_err_to_name(err));
        return err;
    }

    uint32_t written = 0;
    auto check_write = [&](esp_err_t werr) {
        if (err == ESP_OK && werr != ESP_OK) {
            err = werr;
        }
        if (werr == ESP_OK) {
            ++written;
        }
    };

    if (has_flag(mask, SaveMask::Eq)) {
        check_write(nvs_set_blob(handle, nvs_keys::kEqBands, snap.eq_bands, sizeof(snap.eq_bands)));
    }
    if (has_flag(mask, SaveMask::Volume)) {
        check_write(nvs_set_u32(handle, nvs_keys::kVolume, float_to_u32(snap.volume_general_db)));
    }
    if (has_flag(mask, SaveMask::Balance)) {
        check_write(nvs_set_u32(handle, nvs_keys::kBalance, float_to_u32(snap.balance_db)));
    }
    if (has_flag(mask, SaveMask::Source)) {
        check_write(nvs_set_u8(handle, nvs_keys::kSource, snap.src));
    }
    if (has_flag(mask, SaveMask::Framerate)) {
        check_write(nvs_set_u8(handle, nvs_keys::kFramerate, snap.framerate));
    }
    if (has_flag(mask, SaveMask::Delay)) {
        check_write(nvs_set_blob(handle, nvs_keys::kDelays, snap.delays_ms, sizeof(snap.delays_ms)));
    }
    if (has_flag(mask, SaveMask::AnalogVol)) {
        check_write(nvs_set_blob(handle, nvs_keys::kAnalogVol, snap.analog_vol_db,
                                 sizeof(snap.analog_vol_db)));
    }
    if (has_flag(mask, SaveMask::AmpRegs)) {
        check_write(nvs_set_blob(handle, nvs_keys::kAmpRegs, snap.amp_regs, sizeof(snap.amp_regs)));
    }
    if (has_flag(mask, SaveMask::BtName)) {
        const char *name = snap.bt_name[0] ? snap.bt_name : CONFIG_DSPROAMP_BT_DEFAULT_NAME;
        check_write(nvs_set_str(handle, nvs_keys::kBtName, name));
    }
    if (has_flag(mask, SaveMask::LcdCfg)) {
        const uint8_t lcd_raw[4] = {
            snap.lcd.brightness,
            static_cast<uint8_t>(snap.lcd.timeout_ms & 0xFFU),
            static_cast<uint8_t>((snap.lcd.timeout_ms >> 8) & 0xFFU),
            snap.lcd.theme_id,
        };
        check_write(nvs_set_blob(handle, nvs_keys::kLcdCfg, lcd_raw, sizeof(lcd_raw)));
    }
    if (has_flag(mask, SaveMask::TouchCal)) {
        check_write(nvs_set_blob(handle, nvs_keys::kTouchCal, snap.touch_cal.cal_data,
                                 sizeof(snap.touch_cal.cal_data)));
    }

    if (err == ESP_OK) {
        err = nvs_set_u8(handle, nvs_keys::kSchemaVersion, kCurrentSchemaVersion);
    }
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);

    if (err != ESP_OK) {
        taskENTER_CRITICAL(&dirty_lock_);
        dirty_mask_ |= mask;
        taskEXIT_CRITICAL(&dirty_lock_);
        ESP_LOGE(kTag, "Echec NVS commit (mask=0x%03lX) : %s",
                 static_cast<unsigned long>(mask), esp_err_to_name(err));
        return err;
    }

    const int64_t now_ms = esp_timer_get_time() / 1000;
    uint32_t total_saves = 0;
    taskENTER_CRITICAL(&dirty_lock_);
    ++saves_count_;
    keys_written_ += written;
    last_save_ms_ = now_ms;
    total_saves = saves_count_;
    taskEXIT_CRITICAL(&dirty_lock_);

    ESP_LOGI(kTag, "NVS sauvegarde OK (mask=0x%03lX, cles=%lu, total=%lu)",
             static_cast<unsigned long>(mask),
             static_cast<unsigned long>(written),
             static_cast<unsigned long>(total_saves));
    return ESP_OK;
}

esp_err_t ConfigManager::save_all_now() {
    mark_dirty(SaveMask::All);
    return flush_pending();
}

esp_err_t ConfigManager::factory_reset() {
    if (state_mutex_ == nullptr || xSemaphoreTake(state_mutex_, pdMS_TO_TICKS(100)) == pdTRUE) {
        load_factory_defaults();
        if (state_mutex_ != nullptr) {
            xSemaphoreGive(state_mutex_);
        }
    } else {
        return ESP_ERR_TIMEOUT;
    }
    return save_all_now();
}

esp_err_t ConfigManager::start_lazy_saver_task(BaseType_t core_id, UBaseType_t priority) {
    if (saver_task_handle_ != nullptr) {
        return ESP_OK;
    }
    stop_saver_ = false;
    BaseType_t ok = xTaskCreatePinnedToCore(
        lazy_saver_task_entry, "nvs_lazy_saver", kLazySaverStackBytes,
        this, priority, &saver_task_handle_, core_id);
    if (ok != pdPASS) {
        saver_task_handle_ = nullptr;
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(kTag, "Tache nvs_lazy_saver demarree (Core %d, prio %u, debounce=%lu ms)",
             static_cast<int>(core_id), static_cast<unsigned>(priority),
             static_cast<unsigned long>(kSaveDebounceMs));
    return ESP_OK;
}

esp_err_t ConfigManager::stop_lazy_saver_task() {
    if (saver_task_handle_ == nullptr) {
        return ESP_OK;
    }
    stop_saver_ = true;
    for (int i = 0; i < 20 && saver_task_handle_ != nullptr; ++i) {
        vTaskDelay(pdMS_TO_TICKS(25));
    }
    return ESP_OK;
}

void ConfigManager::lazy_saver_task_entry(void *arg) {
    auto *self = static_cast<ConfigManager *>(arg);
    self->lazy_saver_loop();
}

void ConfigManager::lazy_saver_loop() {
    while (!stop_saver_) {
        vTaskDelay(pdMS_TO_TICKS(200));
        if (stop_saver_) {
            break;
        }

        uint32_t mask = 0;
        int64_t last_mod_ms = 0;
        taskENTER_CRITICAL(&dirty_lock_);
        mask = dirty_mask_;
        last_mod_ms = last_modif_ms_;
        taskEXIT_CRITICAL(&dirty_lock_);

        if (mask != 0) {
            const int64_t now_ms = esp_timer_get_time() / 1000;
            if ((now_ms - last_mod_ms) >= static_cast<int64_t>(kSaveDebounceMs)) {
                flush_pending();
            }
        }
    }

    saver_task_handle_ = nullptr;
    vTaskDelete(nullptr);
}

NvsStats ConfigManager::get_stats() const {
    NvsStats s{};
    taskENTER_CRITICAL(&dirty_lock_);
    s.saves_count = saves_count_;
    s.keys_written = keys_written_;
    s.pending_mask = dirty_mask_;
    s.last_save_ms = last_save_ms_;
    taskEXIT_CRITICAL(&dirty_lock_);
    s.first_boot_applied = first_boot_applied_;
    s.task_running = (saver_task_handle_ != nullptr);
    return s;
}

}  // namespace dsproamp::cfg

// ---------------------------------------------------------------------------
// Réglages par map DSP
// ---------------------------------------------------------------------------
namespace dsproamp::cfg {

namespace {
constexpr const char *kTagMap = "config_map";

void map_key(uint32_t profile_id, char (&out)[16]) {
    std::snprintf(out, sizeof(out), "mp_%08lx", static_cast<unsigned long>(profile_id));
}

size_t read_lru(nvs_handle_t handle, uint32_t (&lru)[kMaxMapProfiles]) {
    size_t sz = sizeof(lru);
    if (nvs_get_blob(handle, nvs_keys::kMapLru, lru, &sz) != ESP_OK || (sz % sizeof(uint32_t)) != 0) {
        return 0;
    }
    return sz / sizeof(uint32_t);
}

bool finite_band(const dsp::EqBandConfig &b) {
    return std::isfinite(b.freq) && std::isfinite(b.Q) && std::isfinite(b.S) &&
           std::isfinite(b.bandwidth) && std::isfinite(b.boost) && std::isfinite(b.gain);
}
}  // namespace

esp_err_t ConfigManager::load_map_profile_state() {
    if (map_profile_loaded_) {
        return ESP_OK;
    }
    map_profile_loaded_ = true;
    if (!nvs_ready_) {
        return ESP_ERR_INVALID_STATE;
    }
    nvs_handle_t handle = 0;
    if (nvs_open(kNvsNamespace, NVS_READONLY, &handle) != ESP_OK) {
        return ESP_OK;  // premier démarrage : aucune map mémorisée
    }
    uint32_t id = 0;
    uint32_t crc = 0;
    if (nvs_get_u32(handle, nvs_keys::kMapActive, &id) == ESP_OK) {
        map_profile_known_ = true;
        map_profile_id_ = id;
        if (nvs_get_u32(handle, nvs_keys::kMapActiveCrc, &crc) == ESP_OK) {
            map_profile_crc_ = crc;
        }
    }
    nvs_close(handle);
    return ESP_OK;
}

esp_err_t ConfigManager::activate_map_profile(uint32_t profile_id, uint32_t defaults_crc,
                                              MapSeedFn seed, void *seed_ctx, bool *out_changed) {
    if (out_changed != nullptr) {
        *out_changed = false;
    }
    load_map_profile_state();

    // Copies de travail hors pile (AppConfig ~ 700 o)
    AppConfig *work = new (std::nothrow) AppConfig();
    MapSettingsBlob *blob = new (std::nothrow) MapSettingsBlob();
    if (work == nullptr || blob == nullptr) {
        delete work;
        delete blob;
        return ESP_ERR_NO_MEM;
    }
    if (state_mutex_ == nullptr || xSemaphoreTake(state_mutex_, pdMS_TO_TICKS(200)) == pdTRUE) {
        *work = config_;
        if (state_mutex_ != nullptr) {
            xSemaphoreGive(state_mutex_);
        }
    } else {
        delete work;
        delete blob;
        return ESP_ERR_TIMEOUT;
    }

    enum class Action : uint8_t { Keep, Adopt, Seed, Restore };
    Action action = Action::Keep;
    const bool was_known = map_profile_known_;
    const uint32_t old_id = map_profile_id_;
    const uint32_t old_crc = map_profile_crc_;

    nvs_handle_t handle = 0;
    esp_err_t err = nvs_ready_ ? nvs_open(kNvsNamespace, NVS_READWRITE, &handle) : ESP_ERR_INVALID_STATE;
    const bool nvs_open_ok = (err == ESP_OK);

    if (!was_known) {
        action = Action::Adopt;  // migration : les réglages actuels appartiennent à cette map
    } else if (profile_id == old_id) {
        // Même map : nouvelles valeurs initiales envoyées par l'appli -> elles gagnent
        action = (seed != nullptr && defaults_crc != old_crc) ? Action::Seed : Action::Keep;
    } else {
        // 1) ranger les réglages de la map sortante
        if (nvs_open_ok) {
            MapSettingsBlob out{};
            out.defaults_crc = old_crc;
            std::memcpy(out.eq_bands, work->eq_bands, sizeof(out.eq_bands));
            std::memcpy(out.delays_ms, work->delays_ms, sizeof(out.delays_ms));
            out.src = work->src;
            char key[16];
            map_key(old_id, key);
            const esp_err_t werr = nvs_set_blob(handle, key, &out, sizeof(out));
            if (werr != ESP_OK) {
                ESP_LOGW(kTagMap, "Rangement des reglages de la map %08lx impossible : %s",
                         static_cast<unsigned long>(old_id), esp_err_to_name(werr));
            }
        }
        // 2) restaurer ceux de la map entrante, ou l'initialiser avec ses valeurs
        bool found = false;
        if (nvs_open_ok) {
            char key[16];
            map_key(profile_id, key);
            size_t sz = sizeof(*blob);
            found = nvs_get_blob(handle, key, blob, &sz) == ESP_OK && sz == sizeof(*blob) &&
                    blob->version == 1;
        }
        if (found && (seed == nullptr || blob->defaults_crc == defaults_crc)) {
            action = Action::Restore;
        } else {
            action = (seed != nullptr) ? Action::Seed : Action::Adopt;
        }
    }

    if (action == Action::Restore) {
        for (size_t i = 0; i < dsp::kNumEqBands; ++i) {
            if (finite_band(blob->eq_bands[i])) {
                work->eq_bands[i] = blob->eq_bands[i];
            }
        }
        for (size_t i = 0; i < 3; ++i) {
            if (std::isfinite(blob->delays_ms[i])) {
                work->delays_ms[i] = std::clamp(blob->delays_ms[i], 0.0f, 280.0f);
            }
        }
        if (blob->src <= 3) {
            work->src = blob->src;
        }
    } else if (action == Action::Seed) {
        seed(*work, seed_ctx);
    }

    map_profile_known_ = true;
    map_profile_id_ = profile_id;
    map_profile_crc_ = (action == Action::Keep) ? old_crc : defaults_crc;

    if (nvs_open_ok) {
        // Maps mémorisées, la plus récente d'abord ; la plus ancienne est oubliée
        uint32_t lru[kMaxMapProfiles] = {};
        const size_t n = read_lru(handle, lru);
        uint32_t next[kMaxMapProfiles] = {};
        size_t m = 0;
        next[m++] = profile_id;
        auto push = [&](uint32_t id) {
            for (size_t i = 0; i < m; ++i) {
                if (next[i] == id) {
                    return;
                }
            }
            if (m < kMaxMapProfiles) {
                next[m++] = id;
            } else {
                char key[16];
                map_key(id, key);
                nvs_erase_key(handle, key);
            }
        };
        if (was_known && old_id != profile_id) {
            push(old_id);
        }
        for (size_t i = 0; i < n; ++i) {
            push(lru[i]);
        }
        err = nvs_set_u32(handle, nvs_keys::kMapActive, map_profile_id_);
        if (err == ESP_OK) {
            err = nvs_set_u32(handle, nvs_keys::kMapActiveCrc, map_profile_crc_);
        }
        if (err == ESP_OK) {
            err = nvs_set_blob(handle, nvs_keys::kMapLru, next, m * sizeof(uint32_t));
        }
        if (err == ESP_OK) {
            err = nvs_commit(handle);
        }
        nvs_close(handle);
    }

    const bool settings_changed = (action == Action::Restore || action == Action::Seed);
    if (settings_changed) {
        if (state_mutex_ == nullptr || xSemaphoreTake(state_mutex_, pdMS_TO_TICKS(200)) == pdTRUE) {
            std::memcpy(config_.eq_bands, work->eq_bands, sizeof(config_.eq_bands));
            std::memcpy(config_.delays_ms, work->delays_ms, sizeof(config_.delays_ms));
            config_.src = work->src;
            if (state_mutex_ != nullptr) {
                xSemaphoreGive(state_mutex_);
            }
        }
        mark_dirty(SaveMask::Eq | SaveMask::Delay | SaveMask::Source);
    }
    if (out_changed != nullptr) {
        *out_changed = settings_changed;
    }
    ESP_LOGI(kTagMap, "Map %08lx : reglages %s", static_cast<unsigned long>(profile_id),
             action == Action::Restore ? "restaures"
             : action == Action::Seed  ? "initialises par la map"
             : action == Action::Adopt ? "actuels conserves"
                                       : "inchanges");
    delete work;
    delete blob;
    return err;
}

esp_err_t ConfigManager::rekey_map_profile(uint32_t profile_id, uint32_t defaults_crc) {
    load_map_profile_state();
    const uint32_t old_id = map_profile_id_;
    map_profile_known_ = true;
    map_profile_id_ = profile_id;
    map_profile_crc_ = defaults_crc;
    if (!nvs_ready_) {
        return ESP_ERR_INVALID_STATE;
    }
    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(kNvsNamespace, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }
    uint32_t lru[kMaxMapProfiles] = {};
    const size_t n = read_lru(handle, lru);
    for (size_t i = 0; i < n; ++i) {
        if (lru[i] == old_id) {
            lru[i] = profile_id;
        }
    }
    err = nvs_set_u32(handle, nvs_keys::kMapActive, map_profile_id_);
    if (err == ESP_OK) {
        err = nvs_set_u32(handle, nvs_keys::kMapActiveCrc, map_profile_crc_);
    }
    if (err == ESP_OK && n > 0) {
        err = nvs_set_blob(handle, nvs_keys::kMapLru, lru, n * sizeof(uint32_t));
    }
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}

}  // namespace dsproamp::cfg
