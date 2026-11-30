#include "system_init.hpp"

#include "board_pins.hpp"
#include "esp_chip_info.h"
#include "esp_heap_caps.h"
#include "esp_idf_version.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "gpio_ctrl.hpp"
#include "i2c_bus.hpp"
#include "sdkconfig.h"

namespace dsproamp {

namespace {
constexpr const char *kTag = "system_init";

void bt_audio_gate_cb(bool enabled, void *user_ctx) {
    auto *bt = static_cast<bt::BtSubsystem *>(user_ctx);
    if (bt != nullptr) {
        bt->set_audio_output_enabled(enabled);
    }
}

void log_amp_diagnostics(amp::Tas5760mAmp &amps) {
    amp::RegDump dump{};
    if (amps.read_all_registers(dump) == ESP_OK) {
        constexpr uint8_t kKeyRegs[] = {
            0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x08, 0x10, 0x11,
        };
        for (uint8_t reg : kKeyRegs) {
            ESP_LOGI(kTag, "[AMP REG 0x%02X] AMP0=0x%02X | AMP1=0x%02X",
                     reg, dump.amp0[reg], dump.amp1[reg]);
        }
    }

    for (uint8_t i = 0; i < static_cast<uint8_t>(amp::AmpIndex::kCount); ++i) {
        const auto amp_idx = static_cast<amp::AmpIndex>(i);
        if (amps.is_present(amp_idx)) {
            const auto errs = amps.read_errors(amp_idx);
            ESP_LOGI(kTag, "[AMP%u FAULT] total=%u (CLKE=%u OCE=%u DCE=%u OTE=%u)",
                     static_cast<unsigned>(i), errs.error_count(),
                     errs.clke ? 1U : 0U, errs.oce ? 1U : 0U,
                     errs.dce ? 1U : 0U, errs.ote ? 1U : 0U);
        }
    }
}
}  // namespace

esp_err_t system_init(AppContext &ctx) {
    esp_chip_info_t chip_info = {};
    esp_chip_info(&chip_info);

    ESP_LOGI(kTag, "========================================================");
    ESP_LOGI(kTag, "  DSPROAMP / DUODECA — Firmware Natif ESP-IDF v1.2.0 (Phase 8)");
    ESP_LOGI(kTag, "  IDF %s | CPU %d cores | rev %d",
             esp_get_idf_version(), chip_info.cores, chip_info.revision);
#if defined(CONFIG_DSPROAMP_HW_TFT_TOUCH)
    ESP_LOGI(kTag, "  Cible : HARDWARE_TFT_TOUCH (ST7796 480x320 + XPT2046 + IR)");
#elif defined(CONFIG_DSPROAMP_HW_LCD_2X16)
    ESP_LOGI(kTag, "  Cible : HARDWARE_LCD_2X16 (PCF8574 I2C1)");
#endif
    ESP_LOGI(kTag, "  Heap initial libre : %lu octets",
             static_cast<unsigned long>(esp_get_free_heap_size()));
    ESP_LOGI(kTag, "========================================================");

    // T0 : Séquence de sécurité sans transitoire / "plop" HP
    ESP_ERROR_CHECK(hal::GpioCtrl::init_safe_t0());

    // Primitives inter-tâches & NVS
    ctx.command_queue = xQueueCreate(task_cfg::kCommandQueueLength, task_cfg::kCommandSlotBytes);
    if (ctx.command_queue == nullptr) {
        return ESP_ERR_NO_MEM;
    }
    ctx.input_queue = xQueueCreate(task_cfg::kInputQueueLength, task_cfg::kInputSlotBytes);
    if (ctx.input_queue == nullptr) {
        return ESP_ERR_NO_MEM;
    }

    ESP_ERROR_CHECK(ctx.config.init_nvs());
    ESP_ERROR_CHECK(ctx.config.load_all());
    ctx.app_state_mutex = ctx.config.mutex();

    // Affichage & bus SPI / I2C1
#if defined(CONFIG_DSPROAMP_HW_LCD_2X16)
    ESP_ERROR_CHECK(hal::i2c1().init(pins::kI2c1Port, pins::kLcdI2cSda,
                                     pins::kLcdI2cScl, pins::kI2c1FreqHz, true));
#endif
    ESP_ERROR_CHECK(ctx.display.init());
#if defined(CONFIG_DSPROAMP_HW_TFT_TOUCH)
    ctx.display.set_theme(static_cast<ui::ThemeId>(ctx.config.config().lcd.theme_id));
    ctx.display.touch().set_calibration(ctx.config.config().touch_cal.cal_data);
    ctx.display.set_page(ui::PageId::Initialization);
    ESP_ERROR_CHECK(hal::GpioCtrl::set_backlight(ctx.config.config().lcd.brightness));
#elif defined(CONFIG_DSPROAMP_HW_LCD_2X16)
    ctx.display.set_page(ui::PageId::Initialization);
#endif
    ctx.display.show_boot_progress("Demarrage Duodeca", 15, "Bus I2C & Horloge...");

    // T1 : Bus I2C0 principal
    ESP_ERROR_CHECK(hal::i2c0().init(pins::kI2c0Port, pins::kI2c0Sda,
                                     pins::kI2c0Scl, pins::kI2c0FreqHz, true));

    // T2-T3 : Synthétiseur Si5351A AVANT le scan I2C et l'ADAU1701 (MCLK requis)
    ESP_ERROR_CHECK(ctx.clock.init());
    if (ctx.clock.is_present()) {
        esp_err_t clk_err = ctx.clock.configure_default_clocks();
        if (clk_err != ESP_OK) {
            ESP_LOGE(kTag, "Echec configure_default_clocks Si5351A: %s",
                     esp_err_to_name(clk_err));
        }
    }

    // Scan I2C0 complet (avec MCLK actif)
    ESP_ERROR_CHECK(hal::i2c0().scan());

    // T4-T5 : DSP ADAU1701 (0x34) — chargement map flash (NVS use_flash=1) ou repli usine
    ctx.display.show_boot_progress("Demarrage Duodeca", 35, "Initialisation DSP...");
    ESP_ERROR_CHECK(ctx.dsp.init());
    ESP_ERROR_CHECK(ctx.dsp_map.init(&ctx.dsp, &ctx.amps, &ctx.audio, &ctx.config));
    if (ctx.dsp.is_present()) {
        esp_err_t dsp_err = ctx.dsp_map.load_at_boot();
        if (dsp_err != ESP_OK) {
            ESP_LOGE(kTag, "Echec chargement programme ADAU1701: %s", esp_err_to_name(dsp_err));
        }
    } else {
        ctx.dsp_map.load_at_boot();
        ESP_LOGW(kTag, "ADAU1701 (0x34) absent meme apres MCLK Si5351 — verifier PVDD_IN/AVDD");
    }

    // T6 : Amplificateurs TAS5760M AMP0 (0x6C) et AMP1 (0x6D)
    ctx.display.show_boot_progress("Demarrage Duodeca", 55, "Configuration amplis...");
    ESP_ERROR_CHECK(ctx.amps.init());
    const bool any_amp = ctx.amps.is_present(amp::AmpIndex::kAmp0) ||
                         ctx.amps.is_present(amp::AmpIndex::kAmp1);
    if (any_amp) {
        const auto &cfg = ctx.config.config();
        esp_err_t amp_err = ctx.amps.apply_config(cfg.amp_regs);
        if (amp_err != ESP_OK) {
            ESP_LOGE(kTag, "Echec apply_config TAS5760M: %s", esp_err_to_name(amp_err));
        }
        ctx.amps.set_sleep(true);
    }

    // Attachement des périphériques au gestionnaire audio central
    ESP_ERROR_CHECK(ctx.audio.attach_devices(&ctx.dsp, &ctx.amps, &ctx.clock, &ctx.config));
    {
        const auto &cfg = ctx.config.config();
        ctx.audio.select_sample_rate(static_cast<audio::SampleRate>(cfg.framerate), true);
        ctx.audio.set_volume_balance(cfg.volume_general_db, cfg.balance_db);
        if (ctx.dsp.is_present()) {
            const uint8_t mux_idx = ctx.audio.mux_index_for(cfg.src);  // câblage décrit par la map
            ctx.dsp.set_source_mux(mux_idx);
        }
        hal::GpioCtrl::set_spdif_switch(cfg.src == 3);
    }

    // T7-T8 : Libération reset STM32F446 + attente stabilisation
    ESP_ERROR_CHECK(hal::GpioCtrl::set_stm32_reset(true));
    vTaskDelay(pdMS_TO_TICKS(10));

    // T9 : Sortie de veille & activation HP uniquement si le DSP est opérationnel
    if (any_amp && ctx.dsp.is_present()) {
        ctx.amps.set_sleep(false);
        ESP_ERROR_CHECK(hal::GpioCtrl::set_spkr_sd(true));
        vTaskDelay(pdMS_TO_TICKS(5));
    } else if (any_amp) {
        ESP_LOGW(kTag, "Securite HP : amplis maintenus en veille (SPKR_SD=0) car ADAU1701 absent");
    }

    if (any_amp) {
        log_amp_diagnostics(ctx.amps);
    }

    // T10 : Activation interface ASRC & Bus I2S0 (Master TX 32-bit APLL, arrêté au boot)
    ESP_ERROR_CHECK(hal::GpioCtrl::set_asrc_reset(true));
    ESP_ERROR_CHECK(ctx.audio.init_i2s(CONFIG_DSPROAMP_I2S_SAMPLE_RATE));

    // Entrées physiques (Encodeur PCNT, Bouton(s) façade, Récepteur IR RMT) + tâche Core 1 prio 10
    ESP_ERROR_CHECK(ctx.inputs.init(ctx.input_queue));
    ESP_ERROR_CHECK(ctx.inputs.start_scanner_task(task_cfg::kCoreUiControl,
                                                  task_cfg::kPrioInputScanner));

    // T11 : Moteur Bluetooth Dual Mode (A2DP Sink + AVRCP + BLE NUS + Classic SPP)
    ctx.display.show_boot_progress("Demarrage Duodeca", 80, "Bluetooth Dual Mode...");
    ESP_ERROR_CHECK(ctx.bt.init(ctx.config.config().bt_name, ctx.command_queue, &ctx.audio));
    ctx.audio.set_bt_audio_callback(bt_audio_gate_cb, &ctx.bt);
    ESP_ERROR_CHECK(ctx.audio.select_source(
        static_cast<audio::AudioSource>(ctx.config.config().src)));

    // T12 : Surveillance automatique de cadence USB STM32F446 (250 ms, Core 0 prio 3)
    ESP_ERROR_CHECK(ctx.audio.start_usb_rate_sync_task());

    char bt_mac[18] = {};
    ctx.bt.get_device_mac(bt_mac);

    ctx.display.show_boot_progress("Duodeca v1.2.0", 100, "Systeme Pret — ESP-IDF Natif");

    // Synchronisation de la configuration initiale avant d'armer la sauvegarde différée NVS
    ctx.config.clear_dirty();
    ESP_ERROR_CHECK(ctx.config.start_lazy_saver_task(task_cfg::kCoreUiControl,
                                                     task_cfg::kPrioNvsSaver));

    // Répartiteur de commandes DUODECA unifié (UART0 + BLE NUS + Classic SPP) sur Core 1, prio 8
    ctx.cmd_dispatcher.attach_services({
        &ctx.audio,
        &ctx.amps,
        &ctx.dsp,
        &ctx.dsp_map,
        &ctx.bt,
        &ctx.config,
        &ctx.display,
        ctx.command_queue,
    });
    ESP_ERROR_CHECK(ctx.cmd_dispatcher.start_task(task_cfg::kCoreUiControl,
                                                  task_cfg::kPrioCmdDispatcher));

    // T13 : Tâche IHM / rendu ST7796 + tactile XPT2046 sur Core 1, priorité 5
    ctx.display.attach_services({
        &ctx.audio,
        &ctx.amps,
        &ctx.bt,
        &ctx.config,
        ctx.input_queue,
        &ctx.dsp_map,
    });
    ctx.display.set_page(ui::PageId::Main);
    ESP_ERROR_CHECK(ctx.display.start_ui_task(task_cfg::kCoreUiControl,
                                              task_cfg::kPrioUiRender));

    const size_t free_heap = esp_get_free_heap_size();
    const size_t min_heap = esp_get_minimum_free_heap_size();
    const size_t largest_blk = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
    ESP_LOGI(kTag,
             "Init v1.2.0 terminee (CLK=%d DSP=%d AMP0=%d AMP1=%d BT=%s Src=%s Fs=%s IN_TASK=%d UI_TASK=%d NVS_TASK=%d CMD_TASK=%d) | Free=%u o | Min=%u o | Largest=%u o",
             ctx.clock.is_present() ? 1 : 0,
             ctx.dsp.is_present() ? 1 : 0,
             ctx.amps.is_present(amp::AmpIndex::kAmp0) ? 1 : 0,
             ctx.amps.is_present(amp::AmpIndex::kAmp1) ? 1 : 0,
             bt_mac,
             audio::AudioManager::source_name(ctx.audio.current_source()),
             audio::AudioManager::rate_name(ctx.audio.current_sample_rate()),
             ctx.inputs.is_running() ? 1 : 0,
             ctx.display.is_running() ? 1 : 0,
             ctx.config.is_saver_running() ? 1 : 0,
             ctx.cmd_dispatcher.is_running() ? 1 : 0,
             static_cast<unsigned>(free_heap), static_cast<unsigned>(min_heap),
             static_cast<unsigned>(largest_blk));

    return ESP_OK;
}

}  // namespace dsproamp
