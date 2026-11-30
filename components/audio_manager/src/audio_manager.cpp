#include "audio_manager.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include "board_pins.hpp"
#include "driver/i2s_std.h"
#include "esp_log.h"
#include "gpio_ctrl.hpp"

namespace dsproamp::audio {

namespace {
constexpr const char *kTag = "audio_manager";
}  // namespace

AudioManager::~AudioManager() {
    stop_usb_rate_sync_task();
    deinit_i2s();
    if (audio_mutex_ != nullptr) {
        vSemaphoreDelete(audio_mutex_);
        audio_mutex_ = nullptr;
    }
}

esp_err_t AudioManager::attach_devices(dsp::Adau1701Dsp *dsp, amp::Tas5760mAmp *amps,
                                       clock::Si5351Clock *clock, cfg::ConfigManager *config) {
    if (audio_mutex_ == nullptr) {
        audio_mutex_ = xSemaphoreCreateMutex();
        if (audio_mutex_ == nullptr) {
            return ESP_ERR_NO_MEM;
        }
    }

    dsp_ = dsp;
    amps_ = amps;
    clock_ = clock;
    config_ = config;

    if (config_ != nullptr) {
        const auto &cfg = config_->config();
        current_source_.store((cfg.src <= 3) ? cfg.src : 1);
        current_rate_.store((cfg.framerate <= 3) ? cfg.framerate : 1);
    }
    return ESP_OK;
}

void AudioManager::set_bt_audio_callback(BtAudioEnableCallback cb, void *user_ctx) {
    bt_audio_cb_ = cb;
    bt_audio_cb_ctx_ = user_ctx;
}

esp_err_t AudioManager::init_i2s(uint32_t sample_rate_hz) {
    if (tx_handle_ != nullptr) {
        return ESP_OK;
    }

    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num = 8;
    chan_cfg.dma_frame_num = 256;
    chan_cfg.auto_clear = true;

    esp_err_t err = i2s_new_channel(&chan_cfg, &tx_handle_, nullptr);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "Echec creation canal I2S0 TX: %s", esp_err_to_name(err));
        return err;
    }

    i2s_std_clk_config_t clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(sample_rate_hz);
    clk_cfg.clk_src = I2S_CLK_SRC_APLL;
    clk_cfg.mclk_multiple = I2S_MCLK_MULTIPLE_256;

    i2s_std_slot_config_t slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
        I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO);

    i2s_std_config_t std_cfg = {};
    std_cfg.clk_cfg = clk_cfg;
    std_cfg.slot_cfg = slot_cfg;
    std_cfg.gpio_cfg.mclk = I2S_GPIO_UNUSED;
    std_cfg.gpio_cfg.bclk = pins::kI2sBclk;
    std_cfg.gpio_cfg.ws = pins::kI2sWs;
    std_cfg.gpio_cfg.dout = pins::kI2sDout;
    std_cfg.gpio_cfg.din = I2S_GPIO_UNUSED;

    err = i2s_channel_init_std_mode(tx_handle_, &std_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "Echec init mode STD I2S0: %s", esp_err_to_name(err));
        i2s_del_channel(tx_handle_);
        tx_handle_ = nullptr;
        return err;
    }

    sample_rate_hz_ = sample_rate_hz;
    i2s_running_ = false;
    ESP_LOGI(kTag, "I2S0 initialise (BCLK=%d, WS=%d, DOUT=%d, %lu Hz, APLL, ARRETE au boot)",
             static_cast<int>(pins::kI2sBclk), static_cast<int>(pins::kI2sWs),
             static_cast<int>(pins::kI2sDout), static_cast<unsigned long>(sample_rate_hz));
    return ESP_OK;
}

esp_err_t AudioManager::deinit_i2s() {
    if (tx_handle_ == nullptr) {
        return ESP_OK;
    }
    if (i2s_running_) {
        i2s_channel_disable(tx_handle_);
        i2s_running_ = false;
    }
    esp_err_t err = i2s_del_channel(tx_handle_);
    tx_handle_ = nullptr;
    return err;
}

esp_err_t AudioManager::start_i2s() {
    if (tx_handle_ == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    if (i2s_running_) {
        return ESP_OK;
    }
    esp_err_t err = i2s_channel_enable(tx_handle_);
    if (err == ESP_OK) {
        i2s_running_ = true;
        ESP_LOGI(kTag, "Horloge I2S0 demarree");
    }
    return err;
}

esp_err_t AudioManager::stop_i2s() {
    if (tx_handle_ == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!i2s_running_) {
        return ESP_OK;
    }
    esp_err_t err = i2s_channel_disable(tx_handle_);
    if (err == ESP_OK) {
        i2s_running_ = false;
        ESP_LOGI(kTag, "Horloge I2S0 arretee (protection anti-gresillement analogique)");
    }
    return err;
}

esp_err_t AudioManager::set_i2s_sample_rate(uint32_t sample_rate_hz) {
    if (tx_handle_ == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    if (sample_rate_hz == sample_rate_hz_) {
        return ESP_OK;
    }

    const bool was_running = i2s_running_;
    if (was_running) {
        esp_err_t stop_err = stop_i2s();
        if (stop_err != ESP_OK) {
            return stop_err;
        }
    }

    i2s_std_clk_config_t clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(sample_rate_hz);
    clk_cfg.clk_src = I2S_CLK_SRC_APLL;
    clk_cfg.mclk_multiple = I2S_MCLK_MULTIPLE_256;

    esp_err_t err = i2s_channel_reconfig_std_clock(tx_handle_, &clk_cfg);
    if (err == ESP_OK) {
        sample_rate_hz_ = sample_rate_hz;
        ESP_LOGI(kTag, "Frequence horloge I2S0 reconfiguree a %lu Hz",
                 static_cast<unsigned long>(sample_rate_hz));
    } else {
        ESP_LOGE(kTag, "Echec reconfig horloge I2S0 (%lu Hz) : %s",
                 static_cast<unsigned long>(sample_rate_hz), esp_err_to_name(err));
    }

    if (was_running) {
        esp_err_t start_err = start_i2s();
        if (err == ESP_OK && start_err != ESP_OK) {
            return start_err;
        }
    }
    return err;
}

esp_err_t AudioManager::write_pcm(const void *data, size_t size_bytes,
                                  size_t *bytes_written, uint32_t timeout_ms) {
    if (tx_handle_ == nullptr || !i2s_running_) {
        return ESP_ERR_INVALID_STATE;
    }
    return i2s_channel_write(tx_handle_, data, size_bytes, bytes_written, timeout_ms);
}

esp_err_t AudioManager::write_pcm_16bit_as_32bit(const int16_t *samples,
                                                 size_t frame_count,
                                                 uint32_t timeout_ms) {
    if (tx_handle_ == nullptr || !i2s_running_) {
        return ESP_ERR_INVALID_STATE;
    }
    if (samples == nullptr || frame_count == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    constexpr size_t kChunkFrames = 128;
    int32_t buf_32[kChunkFrames * 2];

    size_t offset = 0;
    while (offset < frame_count) {
        const size_t n = std::min(kChunkFrames, frame_count - offset);
        for (size_t i = 0; i < n * 2; ++i) {
            buf_32[i] = static_cast<int32_t>(samples[offset * 2 + i]) << 16;
        }
        size_t written = 0;
        esp_err_t err = i2s_channel_write(tx_handle_, buf_32, n * 2 * sizeof(int32_t),
                                          &written, timeout_ms);
        if (err != ESP_OK) {
            return err;
        }
        offset += n;
    }
    return ESP_OK;
}

esp_err_t AudioManager::select_source(AudioSource source) {
    const uint8_t src_idx = static_cast<uint8_t>(source);
    if (src_idx > 3) {
        return ESP_ERR_INVALID_ARG;
    }

    if (audio_mutex_ != nullptr) {
        xSemaphoreTake(audio_mutex_, portMAX_DELAY);
    }

    // Quitter USB/SPDIF lève un éventuel blocage 96 kHz (amplis remis en marche)
    if (source != AudioSource::Usb && source != AudioSource::Spdif && rate_blocked_.exchange(false)) {
        if (amps_ != nullptr && dsp_ != nullptr && dsp_->is_present()) {
            amps_->set_sleep(false);
        }
    }

    // Règle critique anti-grésillement : couper I2S0 hors Bluetooth
    if (source != AudioSource::Bluetooth) {
        if (bt_audio_cb_ != nullptr) {
            bt_audio_cb_(false, bt_audio_cb_ctx_);
        }
        if (is_i2s_initialized()) {
            stop_i2s();
        }
    }

    esp_err_t err = ESP_OK;
    const uint8_t dsp_mux_idx = mux_index_for(src_idx);  // entrée du sélecteur décrite par la map
    if (dsp_ != nullptr && dsp_->is_present()) {
        err = dsp_->set_source_mux(dsp_mux_idx);
        if (err == ESP_ERR_NOT_SUPPORTED) {
            err = ESP_OK;
        } else if (err != ESP_OK) {
            ESP_LOGE(kTag, "Echec set_source_mux(%u) : %s",
                     static_cast<unsigned>(dsp_mux_idx), esp_err_to_name(err));
        }
    }

    if (source == AudioSource::Spdif) {
        hal::GpioCtrl::set_spdif_switch(true);
    } else {
        // Sécurité conflit broches LCD 2x16 : éviter de basculer DOUT I2S si partagé
        const bool same_pin_bt =
            (static_cast<int>(pins::kStm32SpdifOn) == static_cast<int>(pins::kI2sDout)) &&
            (source == AudioSource::Bluetooth);
        if (!same_pin_bt) {
            hal::GpioCtrl::set_spdif_switch(false);
        }
    }

    if (source == AudioSource::Bluetooth) {
        if (bt_audio_cb_ != nullptr) {
            bt_audio_cb_(true, bt_audio_cb_ctx_);
        } else if (is_i2s_initialized()) {
            start_i2s();
        }
    }

    current_source_.store(src_idx);
    if (config_ != nullptr) {
        SemaphoreHandle_t cfg_mtx = config_->mutex();
        if (cfg_mtx == nullptr || xSemaphoreTake(cfg_mtx, pdMS_TO_TICKS(20)) == pdTRUE) {
            config_->config().src = src_idx;
            config_->mark_dirty(cfg::SaveMask::Source);
            if (cfg_mtx != nullptr) {
                xSemaphoreGive(cfg_mtx);
            }
        }
    }

    ESP_LOGI(kTag, "Source audio selectionnee : %s (%u) -> mux DSP=%u, SPDIF=%d",
             source_name(source), static_cast<unsigned>(src_idx),
             static_cast<unsigned>(dsp_mux_idx), (source == AudioSource::Spdif) ? 1 : 0);

    // En entrée USB ou SPDIF, aligner immédiatement sur la cadence STM32 si différente
    if (source == AudioSource::Usb || source == AudioSource::Spdif) {
        const uint8_t stm_code = read_stm32_rate_code();
        if (stm_code < 4 && stm_code != current_rate_.load()) {
            ESP_LOGI(kTag, "[STM32] Alignement cadence au passage en %s -> %s",
                     source_name(source), rate_name(static_cast<SampleRate>(stm_code)));
            select_sample_rate_locked(static_cast<SampleRate>(stm_code), false);
        }
    }

    if (audio_mutex_ != nullptr) {
        xSemaphoreGive(audio_mutex_);
    }
    return err;
}

bool AudioManager::master_volume_in_dsp() const {
    return dsp_ != nullptr && dsp_->is_present() && dsp_->has_master_volume();
}

esp_err_t AudioManager::apply_volume_locked(float vol_db, float bal_db) {
    const float vol = std::clamp(vol_db, -103.5f, 24.0f);
    const float bal = std::clamp(bal_db, -24.0f, 24.0f);
    const float vol_droit = std::clamp((bal < 0.0f) ? (vol + bal) : vol, -103.5f, 24.0f);
    const float vol_gauche = std::clamp((bal > 0.0f) ? (vol - bal) : vol, -103.5f, 24.0f);
    const bool muted = muted_.load();

    // Volume maître dans le DSP (rôles 50/51) : les amplis restent à 0 dB pour ne pas
    // atténuer deux fois les haut-parleurs.
    float tas_droit = vol_droit;
    float tas_gauche = vol_gauche;
    esp_err_t err = ESP_OK;
    if (master_volume_in_dsp()) {
        err = dsp_->set_master_volume_db(muted ? dsp::kMasterMuteDb : vol_gauche,
                                         muted ? dsp::kMasterMuteDb : vol_droit);
        if (err == ESP_ERR_NOT_SUPPORTED) {
            err = ESP_OK;
        }
        tas_droit = 0.0f;
        tas_gauche = 0.0f;
    }

    if (amps_ != nullptr) {
        for (uint8_t i = 0; i < static_cast<uint8_t>(amp::AmpIndex::kCount); ++i) {
            const auto amp_idx = static_cast<amp::AmpIndex>(i);
            if (amps_->is_present(amp_idx)) {
                esp_err_t e1 = amps_->set_volume_db(tas_droit, amp_idx, true);
                esp_err_t e2 = amps_->set_volume_db(tas_gauche, amp_idx, false);
                esp_err_t e3 = amps_->set_mute(amp_idx, muted);
                if (err == ESP_OK) {
                    err = (e1 != ESP_OK) ? e1 : ((e2 != ESP_OK) ? e2 : e3);
                }
            }
        }
    }
    return err;
}

esp_err_t AudioManager::set_mute(bool muted) {
    muted_.store(muted);
    float vol = -20.0f;
    float bal = 0.0f;
    if (config_ != nullptr) {
        SemaphoreHandle_t cfg_mtx = config_->mutex();
        if (cfg_mtx == nullptr || xSemaphoreTake(cfg_mtx, pdMS_TO_TICKS(20)) == pdTRUE) {
            vol = config_->config().volume_general_db;
            bal = config_->config().balance_db;
            if (cfg_mtx != nullptr) {
                xSemaphoreGive(cfg_mtx);
            }
        }
    }
    if (audio_mutex_ != nullptr) {
        xSemaphoreTake(audio_mutex_, portMAX_DELAY);
    }
    const esp_err_t err = apply_volume_locked(vol, bal);
    if (audio_mutex_ != nullptr) {
        xSemaphoreGive(audio_mutex_);
    }
    ESP_LOGI(kTag, "Mute=%d", muted ? 1 : 0);
    emit_event("EVT:STATE");
    return err;
}

esp_err_t AudioManager::set_volume_balance(float vol_db, float bal_db) {
    const float vol = std::clamp(vol_db, -103.5f, 24.0f);
    const float bal = std::clamp(bal_db, -24.0f, 24.0f);

    const float vol_droit = std::clamp((bal < 0.0f) ? (vol + bal) : vol, -103.5f, 24.0f);
    const float vol_gauche = std::clamp((bal > 0.0f) ? (vol - bal) : vol, -103.5f, 24.0f);

    if (audio_mutex_ != nullptr) {
        xSemaphoreTake(audio_mutex_, portMAX_DELAY);
    }

    const esp_err_t err = apply_volume_locked(vol, bal);

    if (config_ != nullptr) {
        SemaphoreHandle_t cfg_mtx = config_->mutex();
        if (cfg_mtx == nullptr || xSemaphoreTake(cfg_mtx, pdMS_TO_TICKS(20)) == pdTRUE) {
            config_->config().volume_general_db = vol;
            config_->config().balance_db = bal;
            config_->mark_dirty(cfg::SaveMask::Volume | cfg::SaveMask::Balance);
            if (cfg_mtx != nullptr) {
                xSemaphoreGive(cfg_mtx);
            }
        }
    }

    ESP_LOGI(kTag, "Volume=%.1f dB | Balance=%.1f dB (L=%.1f dB, R=%.1f dB)",
             static_cast<double>(vol), static_cast<double>(bal),
             static_cast<double>(vol_gauche), static_cast<double>(vol_droit));

    if (audio_mutex_ != nullptr) {
        xSemaphoreGive(audio_mutex_);
    }
    return err;
}

esp_err_t AudioManager::apply_eq_band(uint8_t band_index, const dsp::EqBandConfig &band) {
    if (band_index == 0 || band_index >= dsp::kNumEqBands) {
        return ESP_ERR_INVALID_ARG;
    }

    if (audio_mutex_ != nullptr) {
        xSemaphoreTake(audio_mutex_, portMAX_DELAY);
    }

    if (config_ != nullptr) {
        SemaphoreHandle_t cfg_mtx = config_->mutex();
        if (cfg_mtx == nullptr || xSemaphoreTake(cfg_mtx, pdMS_TO_TICKS(20)) == pdTRUE) {
            config_->config().eq_bands[band_index] = band;
            config_->mark_dirty(cfg::SaveMask::Eq);
            if (cfg_mtx != nullptr) {
                xSemaphoreGive(cfg_mtx);
            }
        }
    }

    esp_err_t err = ESP_OK;
    if (dsp_ != nullptr && dsp_->is_present()) {
        err = dsp_->apply_eq_band(band_index, band);
    }

    if (audio_mutex_ != nullptr) {
        xSemaphoreGive(audio_mutex_);
    }
    return err;
}

esp_err_t AudioManager::apply_all_eq_bands() {
    if (audio_mutex_ != nullptr) {
        xSemaphoreTake(audio_mutex_, portMAX_DELAY);
    }
    esp_err_t err = apply_all_eq_and_delays_locked();
    if (audio_mutex_ != nullptr) {
        xSemaphoreGive(audio_mutex_);
    }
    return err;
}

esp_err_t AudioManager::set_delay_ms(uint8_t delay_cell, float delay_ms) {
    if (delay_cell < 1 || delay_cell > 4) {
        return ESP_ERR_INVALID_ARG;
    }

    const float clamped = std::clamp(delay_ms, 0.0f, 280.0f);
    if (audio_mutex_ != nullptr) {
        xSemaphoreTake(audio_mutex_, portMAX_DELAY);
    }

    std::array<float, 3> local_delays = {clamped, clamped, clamped};
    if (config_ != nullptr) {
        SemaphoreHandle_t cfg_mtx = config_->mutex();
        if (cfg_mtx == nullptr || xSemaphoreTake(cfg_mtx, pdMS_TO_TICKS(20)) == pdTRUE) {
            if (delay_cell <= 3) {
                config_->config().delays_ms[delay_cell - 1] = clamped;
                config_->mark_dirty(cfg::SaveMask::Delay);
            }
            for (size_t i = 0; i < 3; ++i) {
                local_delays[i] = config_->config().delays_ms[i];
            }
            if (cfg_mtx != nullptr) {
                xSemaphoreGive(cfg_mtx);
            }
        }
    }

    esp_err_t err = ESP_OK;
    if (dsp_ != nullptr && dsp_->is_present()) {
        if (delay_cell <= 3) {
            err = dsp_->set_delay_ms(delay_cell, clamped);
        } else {
            for (uint8_t c = 1; c <= 3; ++c) {
                esp_err_t e = dsp_->set_delay_ms(c, local_delays[c - 1]);
                if (err == ESP_OK && e != ESP_OK) {
                    err = e;
                }
            }
        }
    }

    if (audio_mutex_ != nullptr) {
        xSemaphoreGive(audio_mutex_);
    }
    return err;
}

esp_err_t AudioManager::set_analog_volume_db(uint8_t channel_mask, float gain_db) {
    channel_mask &= 0x03U;
    if (channel_mask == 0 || !std::isfinite(gain_db)) {
        return ESP_ERR_INVALID_ARG;
    }
    const float clamped = std::clamp(gain_db, cfg::kAnalogVolMinDb, cfg::kAnalogVolMaxDb);
    if (audio_mutex_ != nullptr) {
        xSemaphoreTake(audio_mutex_, portMAX_DELAY);
    }
    if (config_ != nullptr) {
        SemaphoreHandle_t cfg_mtx = config_->mutex();
        if (cfg_mtx == nullptr || xSemaphoreTake(cfg_mtx, pdMS_TO_TICKS(20)) == pdTRUE) {
            for (uint8_t ch = 0; ch < 2; ++ch) {
                if ((channel_mask & (1U << ch)) != 0) {
                    config_->config().analog_vol_db[ch] = clamped;
                }
            }
            config_->mark_dirty(cfg::SaveMask::AnalogVol);
            if (cfg_mtx != nullptr) {
                xSemaphoreGive(cfg_mtx);
            }
        }
    }
    esp_err_t err = ESP_OK;
    if (dsp_ != nullptr && dsp_->is_present()) {
        err = dsp_->set_analog_volume_db(channel_mask, clamped);
    }
    if (audio_mutex_ != nullptr) {
        xSemaphoreGive(audio_mutex_);
    }
    return err;
}

esp_err_t AudioManager::write_dsp_params(uint16_t addr, const int32_t *words, size_t count) {
    if (words == nullptr || count == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (dsp_ == nullptr || !dsp_->is_present()) {
        return ESP_OK;
    }
    if (audio_mutex_ != nullptr) {
        xSemaphoreTake(audio_mutex_, portMAX_DELAY);
    }
    const esp_err_t err = dsp_->safeload_write(addr, words, count);
    if (audio_mutex_ != nullptr) {
        xSemaphoreGive(audio_mutex_);
    }
    return err;
}

bool AudioManager::has_analog_volume(uint8_t channel) const {
    return dsp_ != nullptr && dsp_->has_analog_volume(channel);
}

bool AudioManager::analog_volume_db(uint8_t channel, float &out_db) const {
    if (channel > 1 || !has_analog_volume(channel)) {
        return false;
    }
    if (config_ != nullptr) {
        SemaphoreHandle_t cfg_mtx = config_->mutex();
        float v = NAN;
        if (cfg_mtx == nullptr || xSemaphoreTake(cfg_mtx, pdMS_TO_TICKS(20)) == pdTRUE) {
            v = config_->config().analog_vol_db[channel];
            if (cfg_mtx != nullptr) {
                xSemaphoreGive(cfg_mtx);
            }
        }
        if (std::isfinite(v)) {
            out_db = v;
            return true;
        }
    }
    // Jamais réglé : valeur compilée dans la map (copie de la Parameter RAM)
    return dsp_->read_analog_volume_db(channel, &out_db);
}

esp_err_t AudioManager::select_sample_rate(SampleRate rate, bool is_boot) {
    if (static_cast<uint8_t>(rate) > 3) {
        return ESP_ERR_INVALID_ARG;
    }
    if (audio_mutex_ != nullptr) {
        xSemaphoreTake(audio_mutex_, portMAX_DELAY);
    }
    esp_err_t err = select_sample_rate_locked(rate, is_boot);
    if (audio_mutex_ != nullptr) {
        xSemaphoreGive(audio_mutex_);
    }
    return err;
}

esp_err_t AudioManager::apply_all_eq_and_delays_locked() {
    if (dsp_ == nullptr || !dsp_->is_present() || config_ == nullptr) {
        return ESP_OK;
    }

    std::array<dsp::EqBandConfig, dsp::kNumEqBands> eq_copy{};
    std::array<float, 3> delays_copy = {1.0f, 1.0f, 1.0f};
    std::array<float, 2> avol_copy = {NAN, NAN};
    float vol_copy = -20.0f;
    float bal_copy = 0.0f;
    SemaphoreHandle_t cfg_mtx = config_->mutex();
    if (cfg_mtx == nullptr || xSemaphoreTake(cfg_mtx, pdMS_TO_TICKS(20)) == pdTRUE) {
        vol_copy = config_->config().volume_general_db;
        bal_copy = config_->config().balance_db;
        for (size_t i = 0; i < dsp::kNumEqBands; ++i) {
            eq_copy[i] = config_->config().eq_bands[i];
        }
        for (size_t i = 0; i < 3; ++i) {
            delays_copy[i] = config_->config().delays_ms[i];
        }
        for (size_t i = 0; i < 2; ++i) {
            avol_copy[i] = config_->config().analog_vol_db[i];
        }
        if (cfg_mtx != nullptr) {
            xSemaphoreGive(cfg_mtx);
        }
    } else {
        return ESP_ERR_TIMEOUT;
    }

    for (uint8_t band = 1; band < dsp::kNumEqBands; ++band) {
        esp_err_t err = dsp_->apply_eq_band(band, eq_copy[band]);
        if (err != ESP_OK && err != ESP_ERR_NOT_SUPPORTED) {
            ESP_LOGE(kTag, "Echec apply_eq_band(%u) : %s",
                     static_cast<unsigned>(band), esp_err_to_name(err));
            return err;
        }
    }

    for (uint8_t cell = 1; cell <= 3; ++cell) {
        esp_err_t err = dsp_->set_delay_ms(cell, delays_copy[cell - 1]);
        if (err != ESP_OK && err != ESP_ERR_NOT_SUPPORTED) {
            ESP_LOGE(kTag, "Echec set_delay_ms(%u) : %s",
                     static_cast<unsigned>(cell), esp_err_to_name(err));
            return err;
        }
    }

    // Volumes analogiques réglés par l'utilisateur (NaN = garder la valeur de la map)
    for (uint8_t ch = 0; ch < 2; ++ch) {
        if (!std::isfinite(avol_copy[ch])) {
            continue;
        }
        esp_err_t err = dsp_->set_analog_volume_db(static_cast<uint8_t>(1U << ch), avol_copy[ch]);
        if (err != ESP_OK && err != ESP_ERR_NOT_SUPPORTED) {
            ESP_LOGE(kTag, "Echec volume analogique %c : %s", ch == 0 ? 'G' : 'D', esp_err_to_name(err));
            return err;
        }
    }

    // Volume / balance / mute : la nouvelle map peut avoir (ou perdre) le volume maître DSP
    {
        esp_err_t err = apply_volume_locked(vol_copy, bal_copy);
        if (err != ESP_OK) {
            ESP_LOGW(kTag, "Volume non reapplique : %s", esp_err_to_name(err));
        }
    }

    // Contrôles génériques de la map (DspMapService), après les rôles
    if (post_apply_cb_ != nullptr) {
        post_apply_cb_(post_apply_ctx_);
    }

    return ESP_OK;
}

esp_err_t AudioManager::execute_dsp_reload(esp_err_t (*loader_fn)(void *ctx), void *ctx,
                                           bool force_double_speed_sync,
                                           uint8_t map_sr_mode,
                                           uint8_t map_rate_family,
                                           void (*pre_apply_fn)(void *ctx),
                                           void *pre_apply_ctx) {
    if (loader_fn == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }

    if (audio_mutex_ != nullptr) {
        xSemaphoreTake(audio_mutex_, portMAX_DELAY);
    }

    {
        const SampleRate cur = static_cast<SampleRate>(current_rate_.load());
        const bool cur_double = (cur == SampleRate::Rate88k2 || cur == SampleRate::Rate96k);
        if (cur_double && map_rate_family == kMapRate48kOnly) {
            ESP_LOGW(kTag, "Map refusee : plus de 512 instructions alors que l'ampli est en %s",
                     rate_name(cur));
            if (audio_mutex_ != nullptr) {
                xSemaphoreGive(audio_mutex_);
            }
            return ESP_ERR_NOT_SUPPORTED;
        }
    }
    map_rate_family_.store(map_rate_family);

    const bool has_amp = (amps_ != nullptr) &&
                         (amps_->is_present(amp::AmpIndex::kAmp0) ||
                          amps_->is_present(amp::AmpIndex::kAmp1));
    const bool has_dsp = (dsp_ != nullptr) && dsp_->is_present();

    if (has_amp) {
        amps_->set_sleep(true);
    }

    esp_err_t err = loader_fn(ctx);

    if (err == ESP_OK && has_dsp) {
        const SampleRate cur_rate = static_cast<SampleRate>(current_rate_.load());
        const bool double_speed =
            (cur_rate == SampleRate::Rate88k2 || cur_rate == SampleRate::Rate96k);
        dsp_->set_sample_rate_hz(rate_to_hz(cur_rate));

        if (force_double_speed_sync || (double_speed != (map_sr_mode == 1))) {
            esp_err_t ds_err = dsp_->set_double_speed(double_speed);
            if (ds_err != ESP_OK) {
                err = ds_err;
            }
        }

        if (err == ESP_OK && pre_apply_fn != nullptr) {
            pre_apply_fn(pre_apply_ctx);  // réglages mémorisés pour cette map
        }

        if (err == ESP_OK) {
            esp_err_t eq_err = apply_all_eq_and_delays_locked();
            if (eq_err != ESP_OK) {
                err = eq_err;
            }
        }

        if (err == ESP_OK) {
            const uint8_t cur_src = current_source_.load();
            const uint8_t dsp_mux_idx = mux_index_for(cur_src);
            esp_err_t mux_err = dsp_->set_source_mux(dsp_mux_idx);
            if (mux_err != ESP_OK && mux_err != ESP_ERR_NOT_SUPPORTED) {
                err = mux_err;
            }
        }

    }

    vTaskDelay(pdMS_TO_TICKS(10));

    if (has_amp && has_dsp && err == ESP_OK) {
        amps_->set_sleep(false);
    }

    if (audio_mutex_ != nullptr) {
        xSemaphoreGive(audio_mutex_);
    }
    return err;
}

esp_err_t AudioManager::select_sample_rate_locked(SampleRate rate, bool is_boot) {
    const bool has_amp = (amps_ != nullptr) &&
                         (amps_->is_present(amp::AmpIndex::kAmp0) ||
                          amps_->is_present(amp::AmpIndex::kAmp1));
    const bool has_dsp = (dsp_ != nullptr) && dsp_->is_present();

    // Une map de plus de 512 instructions ne peut pas tourner en double vitesse (88,2/96 kHz)
    const bool wants_double = (rate == SampleRate::Rate88k2 || rate == SampleRate::Rate96k);
    if (wants_double && map_rate_family_.load() == kMapRate48kOnly) {
        if (is_boot) {
            // Au démarrage : repli sur la fréquence simple vitesse de la même famille d'horloge
            rate = (rate == SampleRate::Rate88k2) ? SampleRate::Rate44k1 : SampleRate::Rate48k;
            ESP_LOGW(kTag, "Map trop lourde pour 96 kHz : demarrage en %s", rate_name(rate));
        } else {
            ESP_LOGW(kTag, "Cadence %s refusee : la map DSP active depasse 512 instructions",
                     rate_name(rate));
            if (!rate_blocked_.load()) {
                rate_blocked_.store(true);
                char evt[32];
                std::snprintf(evt, sizeof(evt), "EVT:RATE_BLOCKED,%u", static_cast<unsigned>(rate));
                emit_event(evt);
            }
            // Source USB/SPDIF à 96 kHz : le DSP ne peut pas suivre -> amplis en veille
            const AudioSource src = static_cast<AudioSource>(current_source_.load());
            if (has_amp && (src == AudioSource::Usb || src == AudioSource::Spdif)) {
                amps_->set_sleep(true);
            }
            return ESP_ERR_NOT_SUPPORTED;
        }
    }

    const uint8_t new_idx = static_cast<uint8_t>(rate);
    if (!is_boot && current_rate_.load() == new_idx) {
        if (rate_blocked_.exchange(false) && has_amp && has_dsp) {
            amps_->set_sleep(false);
        }
        return ESP_OK;
    }

    // 1. Mise en veille silencieuse des amplificateurs pendant le changement d'horloge
    if (!is_boot && has_amp) {
        amps_->set_sleep(true);
    }

    // 2. Sélection de la famille d'horloge maître Si5351A (11.2896 MHz vs 12.2880 MHz)
    const clock::ClockFamily target_family =
        (rate == SampleRate::Rate44k1 || rate == SampleRate::Rate88k2)
            ? clock::ClockFamily::kBase44k1_11_2896MHz
            : clock::ClockFamily::kBase48k0_12_288MHz;

    esp_err_t err = ESP_OK;
    if (clock_ != nullptr && clock_->is_present()) {
        if (is_boot || clock_->current_family() != target_family) {
            err = clock_->set_mclk_family(target_family);
            if (err != ESP_OK) {
                ESP_LOGE(kTag, "Echec bascule Si5351A : %s", esp_err_to_name(err));
            }
        }
    }

    // 3. Mode Single-Speed / Double-Speed sur ADAU1701 & TAS5760M
    const bool double_speed = (rate == SampleRate::Rate88k2 || rate == SampleRate::Rate96k);
    const float fs_hz = rate_to_hz(rate);

    if (dsp_ != nullptr) {
        dsp_->set_sample_rate_hz(fs_hz);
        if (has_dsp) {
            esp_err_t dsp_err = dsp_->set_double_speed(double_speed);
            if (dsp_err != ESP_OK) {
                ESP_LOGE(kTag, "Echec set_double_speed(%d) : %s",
                         double_speed ? 1 : 0, esp_err_to_name(dsp_err));
                if (err == ESP_OK) {
                    err = dsp_err;
                }
            }
        }
    }

    if (has_amp) {
        amps_->set_frequency_mode(double_speed);
    }

    // 4. Recalcul & transfert Safeload des 18 bandes EQ + 3 cellules de délai à la nouvelle fs
    esp_err_t safeload_err = apply_all_eq_and_delays_locked();
    if (err == ESP_OK && safeload_err != ESP_OK) {
        err = safeload_err;
    }

    current_rate_.store(new_idx);
    if (config_ != nullptr) {
        SemaphoreHandle_t cfg_mtx = config_->mutex();
        if (cfg_mtx == nullptr || xSemaphoreTake(cfg_mtx, pdMS_TO_TICKS(20)) == pdTRUE) {
            config_->config().framerate = new_idx;
            if (!is_boot) {
                config_->mark_dirty(cfg::SaveMask::Framerate);
            }
            if (cfg_mtx != nullptr) {
                xSemaphoreGive(cfg_mtx);
            }
        }
    }

    vTaskDelay(pdMS_TO_TICKS(10));

    // 5. Sortie de veille des amplificateurs (sauf au boot avant T9)
    rate_blocked_.store(false);
    if (!is_boot && has_amp && has_dsp) {
        amps_->set_sleep(false);
    }
    if (!is_boot) {
        char evt[16];
        std::snprintf(evt, sizeof(evt), "EVT:FS,%u", static_cast<unsigned>(new_idx));
        emit_event(evt);
    }

    uint8_t core_reg[2] = {};
    if (has_dsp && dsp_->read_register(dsp::kCoreRegAddr, core_reg, sizeof(core_reg)) == ESP_OK) {
        ESP_LOGI(kTag,
                 "Cadence active : %s (DoubleSpeed=%d, MCLK=%s) | CoreRegister=0x%02X%02X",
                 rate_name(rate), double_speed ? 1 : 0,
                 (target_family == clock::ClockFamily::kBase44k1_11_2896MHz) ? "11.2896MHz"
                                                                               : "12.2880MHz",
                 core_reg[0], core_reg[1]);
    } else {
        ESP_LOGI(kTag, "Cadence active : %s (DoubleSpeed=%d, MCLK=%s)",
                 rate_name(rate), double_speed ? 1 : 0,
                 (target_family == clock::ClockFamily::kBase44k1_11_2896MHz) ? "11.2896MHz"
                                                                               : "12.2880MHz");
    }

    return err;
}

float AudioManager::rate_to_hz(SampleRate rate) {
    switch (rate) {
        case SampleRate::Rate44k1:
            return 44100.0f;
        case SampleRate::Rate48k:
            return 48000.0f;
        case SampleRate::Rate88k2:
            return 88200.0f;
        case SampleRate::Rate96k:
            return 96000.0f;
        default:
            return 48000.0f;
    }
}

const char *AudioManager::source_name(AudioSource source) {
    switch (source) {
        case AudioSource::Analog:
            return "Analogique";
        case AudioSource::Bluetooth:
            return "Bluetooth";
        case AudioSource::Usb:
            return "USB Audio";
        case AudioSource::Spdif:
            return "SPDIF";
        default:
            return "Inconnue";
    }
}

const char *AudioManager::rate_name(SampleRate rate) {
    switch (rate) {
        case SampleRate::Rate44k1:
            return "44.1 kHz";
        case SampleRate::Rate48k:
            return "48.0 kHz";
        case SampleRate::Rate88k2:
            return "88.2 kHz";
        case SampleRate::Rate96k:
            return "96.0 kHz";
        default:
            return "? kHz";
    }
}

}  // namespace dsproamp::audio
