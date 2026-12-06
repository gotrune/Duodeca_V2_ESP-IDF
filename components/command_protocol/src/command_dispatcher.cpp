#include "command_protocol.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iterator>
#include <vector>
#include "adau1701.hpp"
#include "audio_manager.hpp"
#include "bt_subsystem.hpp"
#include "config_manager.hpp"
#include "display_ui.hpp"
#include "driver/uart.h"
#include "driver/uart_vfs.h"
#include "dspmap_service.hpp"
#include "esp_log.h"
#include "esp_timer.h"
#include "gpio_ctrl.hpp"
#include "i2c_bus.hpp"
#include "tas5760m.hpp"

namespace dsproamp::protocol {

namespace {
constexpr const char *kTag = "command_dispatcher";
constexpr uint32_t kDispatcherStackBytes = 6144;

bool starts_with_ci_prefix(const char *s, const char *prefix) {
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

const char *channel_name(CommandChannel ch) {
    switch (ch) {
        case CommandChannel::BleNus:
            return "BLE_NUS";
        case CommandChannel::BtSpp:
            return "BT_SPP";
        case CommandChannel::Uart:
        default:
            return "UART";
    }
}

bool is_bt_channel(CommandChannel ch) {
    return ch == CommandChannel::BleNus || ch == CommandChannel::BtSpp;
}

bool is_setting_modification(const ParsedCommand &cmd) {
    if (cmd.kind == CommandKind::BtName) {
        return true;
    }
    if (cmd.kind == CommandKind::NumericCsv) {
        switch (cmd.type) {
            case 1:   // Sélection de la source audio
            case 2:   // Volume / Balance / Veille / Volume analogique DSP
            case 3:   // Égaliseur (bandes 1..18)
            case 4:   // Réinitialisation usine
            case 8:   // Cadence audio & registres amplis TAS5760M
            case 10:  // Délais audio
                return true;
            default:
                return false;
        }
    }
    return false;
}

void format_binary_u8(uint8_t v, char out[9]) {
    for (int bit = 7; bit >= 0; --bit) {
        out[7 - bit] = ((v >> bit) & 0x01U) ? '1' : '0';
    }
    out[8] = '\0';
}

class ReplyWriter {
public:
    ReplyWriter(CommandChannel ch, bt::BtSubsystem *bt) : channel_(ch), bt_(bt) {}
    ~ReplyWriter() { flush(); }

    ReplyWriter(const ReplyWriter &) = delete;
    ReplyWriter &operator=(const ReplyWriter &) = delete;

    void write_raw(const char *str, size_t len) {
        if (str == nullptr || len == 0) {
            return;
        }
        if (channel_ == CommandChannel::Uart) {
            std::fwrite(str, 1, len, stdout);
            return;
        }
        if (buf_len_ + len > sizeof(buf_)) {
            flush();
        }
        if (len > sizeof(buf_)) {
            send_bt_packet(str, len);
            return;
        }
        std::memcpy(buf_ + buf_len_, str, len);
        buf_len_ += len;
    }

    void printf_line(const char *fmt, ...) __attribute__((format(printf, 2, 3))) {
        char line[320];
        va_list ap;
        va_start(ap, fmt);
        const int n = std::vsnprintf(line, sizeof(line), fmt, ap);
        va_end(ap);
        if (n <= 0) {
            return;
        }
        const size_t actual = std::min(static_cast<size_t>(n), sizeof(line) - 1);
        write_raw(line, actual);
    }

    void flush() {
        if (channel_ == CommandChannel::Uart) {
            std::fflush(stdout);
            return;
        }
        if (buf_len_ == 0) {
            return;
        }
        send_bt_packet(buf_, buf_len_);
        buf_len_ = 0;
    }

private:
    void send_bt_packet(const char *data, size_t len) {
        if (bt_ == nullptr || len == 0) {
            return;
        }
        if (sent_packets_ > 0 && channel_ == CommandChannel::BleNus) {
            vTaskDelay(pdMS_TO_TICKS(15));
        }
        if (channel_ == CommandChannel::BleNus) {
            bt_->send_ble_notify(reinterpret_cast<const uint8_t *>(data), len);
        } else if (channel_ == CommandChannel::BtSpp) {
            bt_->send_spp(reinterpret_cast<const uint8_t *>(data), len);
        }
        ++sent_packets_;
    }

    CommandChannel channel_;
    bt::BtSubsystem *bt_;
    char buf_[180] = {};
    size_t buf_len_ = 0;
    uint32_t sent_packets_ = 0;
};

}  // namespace

CommandDispatcher::~CommandDispatcher() {
    stop_task();
}

void CommandDispatcher::attach_services(const CommandServices &services) {
    services_ = services;
}

esp_err_t CommandDispatcher::start_task(BaseType_t core_id, UBaseType_t priority) {
    if (task_handle_ != nullptr) {
        return ESP_OK;
    }
    if (services_.command_queue == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }

    stop_requested_ = false;
    uart_lines_.reset();
    if (event_queue_ == nullptr) {
        event_queue_ = xQueueCreate(8, sizeof(EventMsg));
    }
    // Notifications vers les applis : changement de fréquence (audio) et réglages modifiés
    // depuis l'écran / l'encodeur / la télécommande (config).
    if (services_.audio != nullptr) {
        services_.audio->set_event_callback(&CommandDispatcher::audio_event_cb, this);
    }
    if (services_.dsp_map != nullptr) {
        // EVT:CTRL,<id>,<valeur> : contrôle réglé depuis l'écran ou une autre appli
        services_.dsp_map->set_event_callback(&CommandDispatcher::audio_event_cb, this);
    }
    if (services_.config != nullptr) {
        services_.config->set_change_callback(&CommandDispatcher::config_change_cb, this);
    }
    BaseType_t ok = xTaskCreatePinnedToCore(
        task_entry, "cmd_dispatcher", kDispatcherStackBytes,
        this, priority, &task_handle_, core_id);
    if (ok != pdPASS) {
        task_handle_ = nullptr;
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(kTag, "Tache cmd_dispatcher demarree (Core %d, prio %u, UART0+BLE+SPP)",
             static_cast<int>(core_id), static_cast<unsigned>(priority));
    return ESP_OK;
}

esp_err_t CommandDispatcher::stop_task() {
    if (task_handle_ == nullptr) {
        return ESP_OK;
    }
    stop_requested_ = true;
    for (int i = 0; i < 20 && task_handle_ != nullptr; ++i) {
        vTaskDelay(pdMS_TO_TICKS(25));
    }
    return ESP_OK;
}

CommandStats CommandDispatcher::get_stats() const {
    taskENTER_CRITICAL(&stats_lock_);
    CommandStats snap = stats_;
    taskEXIT_CRITICAL(&stats_lock_);
    snap.task_running = (task_handle_ != nullptr);
    return snap;
}

void CommandDispatcher::task_entry(void *arg) {
    auto *self = static_cast<CommandDispatcher *>(arg);
    self->init_uart_console();
    self->task_loop();
}

void CommandDispatcher::init_uart_console() {
    if (!uart_is_driver_installed(UART_NUM_0)) {
        esp_err_t err = uart_driver_install(UART_NUM_0, 512, 0, 0, nullptr, 0);
        if (err != ESP_OK) {
            ESP_LOGW(kTag, "uart_driver_install(UART0) : %s", esp_err_to_name(err));
            uart_driver_ready_ = false;
            return;
        }
    }
    uart_vfs_dev_use_driver(UART_NUM_0);
    uart_driver_ready_ = true;
    ESP_LOGI(kTag, "Console RX UART0 prete (115200 bauds)");
}

void CommandDispatcher::poll_uart_rx() {
    if (!uart_driver_ready_) {
        return;
    }

    uint8_t rx_buf[64];
    int n = 0;
    while ((n = uart_read_bytes(UART_NUM_0, rx_buf, sizeof(rx_buf), 0)) > 0) {
        uart_lines_.feed(
            reinterpret_cast<const char *>(rx_buf), static_cast<size_t>(n),
            [this](const char *line, size_t /*len*/) { process_line(CommandChannel::Uart, line); },
            [this]() { report_line_too_long(CommandChannel::Uart); });
    }
}

void CommandDispatcher::report_line_too_long(CommandChannel channel) {
    taskENTER_CRITICAL(&stats_lock_);
    ++stats_.errors;
    taskEXIT_CRITICAL(&stats_lock_);
    ReplyWriter out(channel, services_.bt);
    out.printf_line("ERR: Ligne trop longue (max %u caracteres) - ignoree\n",
                    static_cast<unsigned>(LineAssembler::kMaxLine));
    out.flush();
}

void CommandDispatcher::handle_message(const CommandMessage &msg) {
    if (msg.line_too_long) {
        report_line_too_long(msg.source_channel);
    } else {
        process_line(msg.source_channel, msg.payload);
    }
}

void CommandDispatcher::task_loop() {
    CommandMessage msg{};
    while (!stop_requested_) {
        if (xQueueReceive(services_.command_queue, &msg, pdMS_TO_TICKS(20)) == pdTRUE) {
            handle_message(msg);
            while (!stop_requested_ && xQueueReceive(services_.command_queue, &msg, 0) == pdTRUE) {
                handle_message(msg);
            }
        }
        poll_uart_rx();
        drain_events();
        // Sauvegarde différée en NVS des contrôles réglés (la map n'est jamais modifiée)
        if (services_.dsp_map != nullptr) {
            services_.dsp_map->poll(esp_timer_get_time() / 1000);
        }
    }

    task_handle_ = nullptr;
    vTaskDelete(nullptr);
}

void CommandDispatcher::post_event(const char *line) {
    if (event_queue_ == nullptr || line == nullptr) {
        return;
    }
    EventMsg ev{};
    std::snprintf(ev.line, sizeof(ev.line), "%s", line);
    xQueueSend(event_queue_, &ev, 0);
}

void CommandDispatcher::audio_event_cb(const char *line, void *ctx) {
    static_cast<CommandDispatcher *>(ctx)->post_event(line);
}

void CommandDispatcher::config_change_cb(uint32_t /*mask*/, void *ctx) {
    auto *self = static_cast<CommandDispatcher *>(ctx);
    // Les modifications faites par une commande sont déjà connues de l'appli émettrice :
    // seules celles venant de l'ampli lui-même (écran, encodeur, IR) sont notifiées.
    if (self->task_handle_ != nullptr && xTaskGetCurrentTaskHandle() == self->task_handle_) {
        return;
    }
    self->state_event_pending_ = true;
}

void CommandDispatcher::broadcast(const char *line) {
    char buf[52];
    const int n = std::snprintf(buf, sizeof(buf), "%s\n", line);
    if (n <= 0) {
        return;
    }
    const size_t len = std::min(static_cast<size_t>(n), sizeof(buf) - 1);
    std::fwrite(buf, 1, len, stdout);
    std::fflush(stdout);
    if (services_.bt != nullptr) {
        if (services_.bt->is_ble_connected()) {
            services_.bt->send_ble_notify(reinterpret_cast<const uint8_t *>(buf), len);
        }
        if (services_.bt->is_spp_connected()) {
            services_.bt->send_spp(reinterpret_cast<const uint8_t *>(buf), len);
        }
    }
}

void CommandDispatcher::drain_events() {
    EventMsg ev{};
    while (event_queue_ != nullptr && xQueueReceive(event_queue_, &ev, 0) == pdTRUE) {
        broadcast(ev.line);
    }
    const int64_t now = esp_timer_get_time() / 1000;
    if (state_event_pending_ && (now - last_state_event_ms_) >= 300) {
        state_event_pending_ = false;
        last_state_event_ms_ = now;
        broadcast("EVT:STATE");
    }
}

esp_err_t CommandDispatcher::process_line(CommandChannel channel, const char *line) {
    if (line == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    while (*line == ' ' || *line == '\t' || *line == '\r' || *line == '\n') {
        ++line;
    }
    if (*line == '\0') {
        return ESP_OK;
    }

    taskENTER_CRITICAL(&stats_lock_);
    switch (channel) {
        case CommandChannel::BleNus:
            ++stats_.ble_cmds;
            break;
        case CommandChannel::BtSpp:
            ++stats_.spp_cmds;
            break;
        case CommandChannel::Uart:
        default:
            ++stats_.uart_cmds;
            break;
    }
    taskEXIT_CRITICAL(&stats_lock_);

    // N'afficher le log IDF sur stdout que pour BLE et SPP afin d'éviter de polluer
    // le flux série UART attendu en format brut par l'application de bureau (Python/PyQt).
    if (channel != CommandChannel::Uart) {
        ESP_LOGI(kTag, "[CMD %s] '%s'", channel_name(channel), line);
    }

    // Registres des amplis TAS5760M : AMP:READ / AMP:REG
    if (starts_with_ci_prefix(line, "AMP:")) {
        const esp_err_t err = handle_amp_line(channel, line);
        if (err != ESP_OK) {
            taskENTER_CRITICAL(&stats_lock_);
            ++stats_.errors;
            taskEXIT_CRITICAL(&stats_lock_);
        }
        return err;
    }

    // Contrôles génériques de la map : CTRL:LIST / GET / SET (réponses multi-lignes)
    if (starts_with_ci_prefix(line, "CTRL:")) {
        ReplyWriter out(channel, services_.bt);
        if (services_.dsp_map == nullptr) {
            out.printf_line("CTRL:ERR,SERVICE_UNAVAILABLE\n");
            return ESP_ERR_INVALID_STATE;
        }
        auto emit = [](const char *l, void *ctx) {
            static_cast<ReplyWriter *>(ctx)->write_raw(l, std::strlen(l));
        };
        const esp_err_t err = services_.dsp_map->handle_ctrl(line, emit, &out);
        out.flush();
        if (err != ESP_OK) {
            taskENTER_CRITICAL(&stats_lock_);
            ++stats_.errors;
            taskEXIT_CRITICAL(&stats_lock_);
        }
        return err;
    }

    // Interception DSPMAP: / DSPPARAM: / DSPDESIGN: avant CommandParser::parse
    // (car ParsedCommand::text_arg[64] et parse_numeric_payload sont trop courts pour DATA).
    if (starts_with_ci_prefix(line, "DSPMAP:") || starts_with_ci_prefix(line, "DSPPARAM:") ||
        starts_with_ci_prefix(line, "DSPDESIGN:")) {
        ReplyWriter out(channel, services_.bt);
        if (services_.dsp_map == nullptr) {
            taskENTER_CRITICAL(&stats_lock_);
            ++stats_.errors;
            taskEXIT_CRITICAL(&stats_lock_);
            out.printf_line("DSPMAP:ERR,SERVICE_UNAVAILABLE\n");
            return ESP_ERR_INVALID_STATE;
        }

        char reply[160] = {};
        const esp_err_t err = services_.dsp_map->handle_command(line, reply, sizeof(reply));
        if (err != ESP_OK) {
            taskENTER_CRITICAL(&stats_lock_);
            ++stats_.errors;
            taskEXIT_CRITICAL(&stats_lock_);
        }
        out.write_raw(reply, std::strlen(reply));
        out.flush();

        const bool map_changed = starts_with_ci_prefix(line, "DSPMAP:LOAD") ||
                                 starts_with_ci_prefix(line, "DSPMAP:DEFAULT") ||
                                 starts_with_ci_prefix(line, "DSPMAP:SAVE") ||
                                 starts_with_ci_prefix(line, "DSPMAP:UPDATE");
        if (err == ESP_OK && map_changed) {
            post_event("EVT:MAP");
        }
        if (err == ESP_OK && is_bt_channel(channel) && services_.display != nullptr &&
            (starts_with_ci_prefix(line, "DSPMAP:LOAD") ||
             starts_with_ci_prefix(line, "DSPMAP:DEFAULT"))) {
            services_.display->wake_screen();
        }
        return err;
    }

    ParsedCommand cmd{};
    if (!CommandParser::parse(line, cmd)) {
        taskENTER_CRITICAL(&stats_lock_);
        ++stats_.errors;
        taskEXIT_CRITICAL(&stats_lock_);

        ReplyWriter out(channel, services_.bt);
        out.printf_line("ERR: Commande inconnue: %.80s\n", line);
        return ESP_ERR_INVALID_ARG;
    }

    const esp_err_t err = dispatch(channel, cmd);
    if (err == ESP_OK && is_bt_channel(channel) && is_setting_modification(cmd) &&
        services_.display != nullptr) {
        services_.display->wake_screen();
    }
    return err;
}

esp_err_t CommandDispatcher::dispatch(CommandChannel channel, const ParsedCommand &cmd) {
    ReplyWriter out(channel, services_.bt);
    auto record_err = [&]() {
        taskENTER_CRITICAL(&stats_lock_);
        ++stats_.errors;
        taskEXIT_CRITICAL(&stats_lock_);
    };

    if (cmd.kind == CommandKind::BtName) {
        const size_t n = std::strlen(cmd.text_arg);
        if (n == 0) {
            record_err();
            out.printf_line("Nom Bluetooth vide - commande ignoree\n");
            return ESP_ERR_INVALID_ARG;
        }
        if (n > 50) {
            record_err();
            out.printf_line("Nom Bluetooth trop long (max 50 caracteres)\n");
            return ESP_ERR_INVALID_ARG;
        }

        bool changed = false;
        if (services_.config != nullptr) {
            SemaphoreHandle_t mtx = services_.config->mutex();
            if (mtx == nullptr || xSemaphoreTake(mtx, pdMS_TO_TICKS(50)) == pdTRUE) {
                auto &cfg = services_.config->config();
                changed = (std::strcmp(cfg.bt_name, cmd.text_arg) != 0);
                std::snprintf(cfg.bt_name, sizeof(cfg.bt_name), "%.50s", cmd.text_arg);
                services_.config->mark_dirty(cfg::SaveMask::BtName);
                if (mtx != nullptr) {
                    xSemaphoreGive(mtx);
                }
            }
        }

        out.printf_line("Nom Bluetooth modifie: %.50s\n", cmd.text_arg);
        out.flush();

        if (changed && services_.bt != nullptr) {
            services_.bt->restart_with_name(cmd.text_arg);
        }
        if (services_.display != nullptr) {
            services_.display->force_redraw();
        }
        return ESP_OK;
    }

    if (cmd.kind != CommandKind::NumericCsv) {
        record_err();
        out.printf_line("ERR: Commande non supportee\n");
        return ESP_ERR_INVALID_ARG;
    }

    switch (cmd.type) {
        case 1: {  // Sélection de la source audio : 1,source,0,0
            if (cmd.module < 0 || cmd.module > 3) {
                record_err();
                out.printf_line("ERR: Source invalide: %ld (0..3)\n",
                                static_cast<long>(cmd.module));
                return ESP_ERR_INVALID_ARG;
            }
            if (services_.audio == nullptr) {
                return ESP_ERR_INVALID_STATE;
            }
            const auto src = static_cast<audio::AudioSource>(cmd.module);
            esp_err_t err = services_.audio->select_source(src);
            out.printf_line("Source: %s (%ld)\n",
                            audio::AudioManager::source_name(src),
                            static_cast<long>(cmd.module));
            return err;
        }

        case 2: {  // Volume / Balance / Veille / Volume analogique DSP
            float cur_vol = -20.0f;
            float cur_bal = 0.0f;
            if (services_.config != nullptr) {
                SemaphoreHandle_t mtx = services_.config->mutex();
                if (mtx == nullptr || xSemaphoreTake(mtx, pdMS_TO_TICKS(50)) == pdTRUE) {
                    cur_vol = services_.config->config().volume_general_db;
                    cur_bal = services_.config->config().balance_db;
                    if (mtx != nullptr) {
                        xSemaphoreGive(mtx);
                    }
                }
            }

            if (cmd.module == 1) {
                if (services_.audio == nullptr) {
                    return ESP_ERR_INVALID_STATE;
                }
                const float vol = std::clamp(cmd.value, -103.5f, 24.0f);
                esp_err_t err = services_.audio->set_volume_balance(vol, cur_bal);
                out.printf_line("Volume: %.1f dB\n", static_cast<double>(vol));
                return err;
            }
            if (cmd.module == 2) {
                if (services_.audio == nullptr) {
                    return ESP_ERR_INVALID_STATE;
                }
                const float bal = std::clamp(cmd.value, -24.0f, 24.0f);
                esp_err_t err = services_.audio->set_volume_balance(cur_vol, bal);
                out.printf_line("Balance: %.1f dB\n", static_cast<double>(bal));
                return err;
            }
            if (cmd.module == 3) {
                if (services_.amps == nullptr) {
                    return ESP_ERR_INVALID_STATE;
                }
                const bool sleep = (cmd.select != 0);
                esp_err_t err = services_.amps->set_sleep(sleep);
                out.printf_line("Sleep: %d\n", sleep ? 1 : 0);
                return err;
            }
            if (cmd.module == 4) {
                if (services_.audio == nullptr) {
                    return ESP_ERR_INVALID_STATE;
                }
                if (cmd.select < 1 || cmd.select > 3) {
                    record_err();
                    out.printf_line("ERR: Select vol analogique invalide: %ld (1..3)\n",
                                    static_cast<long>(cmd.select));
                    return ESP_ERR_INVALID_ARG;
                }
                const float gdb = std::clamp(cmd.value, -80.0f, 24.0f);
                // Via AudioManager : valeur mémorisée (NVS) et partagée avec l'écran de l'ampli
                esp_err_t err = services_.audio->set_analog_volume_db(
                    static_cast<uint8_t>(cmd.select), gdb);
                out.printf_line("Vol analogique: %.1f dB\n", static_cast<double>(gdb));
                return err;
            }

            if (cmd.module == 5) {  // Mute : 2,5,0,1 coupe / 2,5,0,0 rétablit
                if (services_.audio == nullptr) {
                    return ESP_ERR_INVALID_STATE;
                }
                const bool muted = std::lround(cmd.value) != 0;
                esp_err_t err = services_.audio->set_mute(muted);
                out.printf_line("Mute: %d\n", muted ? 1 : 0);
                return err;
            }

            record_err();
            out.printf_line("ERR: Module Type 2 invalide: %ld (1..5)\n",
                            static_cast<long>(cmd.module));
            return ESP_ERR_INVALID_ARG;
        }

        case 3: {  // Modification d'une bande EQ (1..18)
            if (cmd.module < 1 || cmd.module >= static_cast<int32_t>(dsp::kNumEqBands)) {
                record_err();
                out.printf_line("ERR: Bande EQ invalide: %ld (1..18)\n",
                                static_cast<long>(cmd.module));
                return ESP_ERR_INVALID_ARG;
            }
            if (cmd.select < 1 || cmd.select > 8) {
                record_err();
                out.printf_line("ERR: Parametre EQ invalide: %ld (1..8)\n",
                                static_cast<long>(cmd.select));
                return ESP_ERR_INVALID_ARG;
            }
            if (services_.audio == nullptr || services_.config == nullptr) {
                return ESP_ERR_INVALID_STATE;
            }

            dsp::EqBandConfig band{};
            SemaphoreHandle_t mtx = services_.config->mutex();
            if (mtx == nullptr || xSemaphoreTake(mtx, pdMS_TO_TICKS(50)) == pdTRUE) {
                band = services_.config->config().eq_bands[cmd.module];
                if (mtx != nullptr) {
                    xSemaphoreGive(mtx);
                }
            } else {
                return ESP_ERR_TIMEOUT;
            }

            switch (cmd.select) {
                case 1:
                    band.freq = std::clamp(cmd.value, 20.0f, 20000.0f);
                    break;
                case 2:
                    band.Q = std::clamp(cmd.value, 0.1f, 10.0f);
                    break;
                case 3:
                    band.gain = std::clamp(cmd.value, -15.0f, 15.0f);
                    break;
                case 4:
                    band.boost = std::clamp(cmd.value, -15.0f, 15.0f);
                    break;
                case 5:
                    band.state = (std::lround(cmd.value) != 0) ? dsp::EqState::On : dsp::EqState::Off;
                    break;
                case 6: {
                    const long ft = std::clamp<long>(std::lround(cmd.value), 0, 11);
                    band.filter_type = static_cast<dsp::FilterType>(ft);
                    break;
                }
                case 7:
                    band.S = std::clamp(cmd.value, 0.1f, 10.0f);
                    break;
                case 8:
                    band.bandwidth = std::clamp(cmd.value, 0.1f, 10.0f);
                    break;
                default:
                    break;
            }

            esp_err_t err = services_.audio->apply_eq_band(
                static_cast<uint8_t>(cmd.module), band);
            out.printf_line("EQ band %ld param %ld = %.2f\n",
                            static_cast<long>(cmd.module),
                            static_cast<long>(cmd.select),
                            static_cast<double>(cmd.value));
            return err;
        }

        case 4: {  // Réinitialisation usine complète : 4,0,0,0
            if (cmd.module != 0 || cmd.select != 0 || std::fabs(cmd.value) > 0.001f) {
                record_err();
                out.printf_line("ERR: Syntaxe Type 4 attendue: 4,0,0,0\n");
                return ESP_ERR_INVALID_ARG;
            }
            if (services_.config == nullptr) {
                return ESP_ERR_INVALID_STATE;
            }

            char old_bt[52] = {};
            {
                SemaphoreHandle_t mtx = services_.config->mutex();
                if (mtx == nullptr || xSemaphoreTake(mtx, pdMS_TO_TICKS(50)) == pdTRUE) {
                    std::snprintf(old_bt, sizeof(old_bt), "%.50s",
                                  services_.config->config().bt_name);
                    if (mtx != nullptr) {
                        xSemaphoreGive(mtx);
                    }
                }
            }

            esp_err_t err = services_.config->factory_reset();
            if (err != ESP_OK) {
                out.printf_line("ERR: Factory reset NVS echoue (%s)\n", esp_err_to_name(err));
                return err;
            }

            cfg::AppConfig def_cfg{};
            {
                SemaphoreHandle_t mtx = services_.config->mutex();
                if (mtx == nullptr || xSemaphoreTake(mtx, pdMS_TO_TICKS(50)) == pdTRUE) {
                    def_cfg = services_.config->config();
                    if (mtx != nullptr) {
                        xSemaphoreGive(mtx);
                    }
                }
            }

            if (services_.amps != nullptr) {
                services_.amps->apply_config(def_cfg.amp_regs);
            }
            if (services_.audio != nullptr) {
                services_.audio->select_sample_rate(
                    static_cast<audio::SampleRate>(def_cfg.framerate), false);
                services_.audio->apply_all_eq_bands();
                services_.audio->set_volume_balance(def_cfg.volume_general_db, def_cfg.balance_db);
                services_.audio->select_source(static_cast<audio::AudioSource>(def_cfg.src));
            }
            if (services_.amps != nullptr) {
                uint8_t cached[2][amp::kRegCount]{};
                services_.amps->get_cached_registers(cached);
                SemaphoreHandle_t mtx = services_.config->mutex();
                if (mtx == nullptr || xSemaphoreTake(mtx, pdMS_TO_TICKS(50)) == pdTRUE) {
                    std::memcpy(services_.config->config().amp_regs, cached, sizeof(cached));
                    if (mtx != nullptr) {
                        xSemaphoreGive(mtx);
                    }
                }
            }
            services_.config->save_all_now();

            if (services_.display != nullptr) {
                services_.display->wake_screen();
                services_.display->set_theme(static_cast<ui::ThemeId>(def_cfg.lcd.theme_id));
                services_.display->touch().set_calibration(def_cfg.touch_cal.cal_data);
#if defined(CONFIG_DSPROAMP_HW_TFT_TOUCH)
                hal::GpioCtrl::set_backlight(def_cfg.lcd.brightness);
#endif
                services_.display->force_redraw();
            }

            out.printf_line("Factory reset OK\n");
            out.flush();

            if (services_.bt != nullptr && std::strcmp(old_bt, def_cfg.bt_name) != 0) {
                services_.bt->restart_with_name(def_cfg.bt_name);
            }
            return ESP_OK;
        }

        case 5: {  // Dump complet des 18 registres des deux amplificateurs
            if (services_.amps == nullptr) {
                return ESP_ERR_INVALID_STATE;
            }
            amp::RegDump dump{};
            esp_err_t err = services_.amps->read_all_registers(dump);
            for (size_t i = 0; i < amp::kRegCount; ++i) {
                out.printf_line("Reg 0x%02X | AMP0: 0x%02X | AMP1: 0x%02X\n",
                                static_cast<unsigned>(i),
                                dump.amp0[i], dump.amp1[i]);
            }
            return err;
        }

        case 6: {  // Affichage brut des registres amplis (module=0) ou CoreReg DSP (module=1)
            if (cmd.module == 0) {
                if (services_.amps == nullptr) {
                    return ESP_ERR_INVALID_STATE;
                }
                const uint8_t reg =
                    (cmd.select > 0 && cmd.select < static_cast<int32_t>(amp::kRegCount))
                        ? static_cast<uint8_t>(cmd.select)
                        : static_cast<uint8_t>(amp::Register::Fault);
                uint8_t v0 = 0xFF;
                uint8_t v1 = 0xFF;
                services_.amps->read_register(amp::AmpIndex::kAmp0, reg, &v0);
                services_.amps->read_register(amp::AmpIndex::kAmp1, reg, &v1);
                char b0[9];
                char b1[9];
                format_binary_u8(v0, b0);
                format_binary_u8(v1, b1);
                out.printf_line("%s %s\n", b0, b1);
                return ESP_OK;
            }
            if (cmd.module == 1) {
                if (services_.dsp == nullptr) {
                    return ESP_ERR_INVALID_STATE;
                }
                uint8_t core[2] = {0xFF, 0xFF};
                esp_err_t err = services_.dsp->read_register(dsp::kCoreRegAddr, core, sizeof(core));
                out.printf_line("CoreReg: 0x%02X%02X\n", core[0], core[1]);
                return err;
            }
            record_err();
            out.printf_line("ERR: Module Type 6 invalide: %ld (0..1)\n",
                            static_cast<long>(cmd.module));
            return ESP_ERR_INVALID_ARG;
        }

        case 7: {  // Bascule STM32 BOOT0 pour DFU
            esp_err_t err = hal::GpioCtrl::toggle_stm32_boot0();
            out.printf_line("%d\n", hal::GpioCtrl::get_stm32_boot0() ? 1 : 0);
            return err;
        }

        case 8: {  // Paramétrage bas niveau TAS5760M & cadence audio
            if (cmd.module == 1) {
                if (services_.audio == nullptr) {
                    return ESP_ERR_INVALID_STATE;
                }
                const long rate = std::lround(cmd.value);
                if (rate < 0 || rate > 3) {
                    record_err();
                    out.printf_line("ERR: Cadence invalide: %ld (0..3)\n", rate);
                    return ESP_ERR_INVALID_ARG;
                }
                const auto sr = static_cast<audio::SampleRate>(rate);
                esp_err_t err = services_.audio->select_sample_rate(sr, false);
                if (err == ESP_ERR_NOT_SUPPORTED) {
                    record_err();
                    out.printf_line("ERR: Map trop lourde pour 96 kHz (%s refusee)\n",
                                    audio::AudioManager::rate_name(sr));
                    return err;
                }
                out.printf_line("Framerate: %s (%ld)\n",
                                audio::AudioManager::rate_name(sr), rate);
                return err;
            }

            if (services_.amps == nullptr) {
                return ESP_ERR_INVALID_STATE;
            }

            esp_err_t err = ESP_OK;
            switch (cmd.module) {
                case 2: {  // Volume canal matériel 0..3 (AMP0-R, AMP0-L, AMP1-R, AMP1-L)
                    if (cmd.select < 0 || cmd.select > 3) {
                        record_err();
                        out.printf_line("ERR: Canal ampli invalide: %ld (0..3)\n",
                                        static_cast<long>(cmd.select));
                        return ESP_ERR_INVALID_ARG;
                    }
                    const auto amp_idx = (cmd.select >= 2) ? amp::AmpIndex::kAmp1 : amp::AmpIndex::kAmp0;
                    const bool left_ch = ((cmd.select % 2) != 0);
                    err = services_.amps->set_volume_db(cmd.value, amp_idx, left_ch);
                    break;
                }
                case 3: {
                    const uint8_t g = static_cast<uint8_t>(
                        std::clamp<long>(std::lround(cmd.value), 0, 3));
                    err = services_.amps->set_gain(g, cmd.select != 0, amp::AmpIndex::kAmp0);
                    break;
                }
                case 4: {
                    const uint8_t g = static_cast<uint8_t>(
                        std::clamp<long>(std::lround(cmd.value), 0, 3));
                    err = services_.amps->set_gain(g, cmd.select != 0, amp::AmpIndex::kAmp1);
                    break;
                }
                case 5: {
                    const uint8_t m = static_cast<uint8_t>(
                        std::clamp<long>(std::lround(cmd.value), 0, 7));
                    err = services_.amps->set_pwm_mode(m);
                    break;
                }
                case 6: {
                    const auto amp_idx = (cmd.select == 1) ? amp::AmpIndex::kAmp1 : amp::AmpIndex::kAmp0;
                    err = services_.amps->set_pbtl_mode(amp_idx, std::lround(cmd.value) != 0);
                    break;
                }
                case 7: {
                    const auto amp_idx = (cmd.select == 1) ? amp::AmpIndex::kAmp1 : amp::AmpIndex::kAmp0;
                    err = services_.amps->set_channel_mode(amp_idx, std::lround(cmd.value) != 0);
                    break;
                }
                default:
                    record_err();
                    out.printf_line("ERR: Module Type 8 invalide: %ld (1..7)\n",
                                    static_cast<long>(cmd.module));
                    return ESP_ERR_INVALID_ARG;
            }

            persist_amp_registers();

            out.printf_line("AMP cfg mod=%ld sel=%ld val=%.2f OK\n",
                            static_cast<long>(cmd.module),
                            static_cast<long>(cmd.select),
                            static_cast<double>(cmd.value));
            return err;
        }

        case 9: {  // Lecture complète de la configuration (readAll)
            if (services_.config == nullptr) {
                return ESP_ERR_INVALID_STATE;
            }
            cfg::AppConfig snap{};
            {
                SemaphoreHandle_t mtx = services_.config->mutex();
                if (mtx == nullptr || xSemaphoreTake(mtx, pdMS_TO_TICKS(50)) == pdTRUE) {
                    snap = services_.config->config();
                    if (mtx != nullptr) {
                        xSemaphoreGive(mtx);
                    }
                } else {
                    return ESP_ERR_TIMEOUT;
                }
            }

            for (int i = 0; i < static_cast<int>(dsp::kNumEqBands); ++i) {
                const auto &b = snap.eq_bands[i];
                out.printf_line("%d, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %u, %u\n",
                                i,
                                static_cast<double>(b.freq),
                                static_cast<double>(b.gain),
                                static_cast<double>(b.boost),
                                static_cast<double>(b.Q),
                                static_cast<double>(b.S),
                                static_cast<double>(b.bandwidth),
                                static_cast<unsigned>(b.state),
                                static_cast<unsigned>(b.filter_type));
            }
            out.printf_line("Fin\n");

            // Délais au dixième de ms (précision des réglages de l'appli)
            out.printf_line("%.2f, %.2f, %u, %u, %.1f, %.1f, %.1f\n",
                            static_cast<double>(snap.volume_general_db),
                            static_cast<double>(snap.balance_db),
                            static_cast<unsigned>(snap.src),
                            static_cast<unsigned>(snap.framerate),
                            static_cast<double>(snap.delays_ms[0]),
                            static_cast<double>(snap.delays_ms[1]),
                            static_cast<double>(snap.delays_ms[2]));
            // Volume analogique DSP G/D (rôles 48/49) : « nan » si la map n'a pas le rôle.
            // Ligne ajoutée : les applis anciennes l'ignorent (format global à 7 champs).
            {
                float av[2] = {NAN, NAN};
                for (uint8_t ch = 0; ch < 2; ++ch) {
                    if (services_.audio != nullptr) {
                        services_.audio->analog_volume_db(ch, av[ch]);
                    }
                }
                out.printf_line("avol, %.1f, %.1f\n", static_cast<double>(av[0]), static_cast<double>(av[1]));
            }
            // Mute et volume maître DSP (rôles 50/51) : ligne ignorée par les applis anciennes
            if (services_.audio != nullptr) {
                out.printf_line("mute, %d, %d\n", services_.audio->is_muted() ? 1 : 0,
                                services_.audio->master_volume_in_dsp() ? 1 : 0);
            }
            out.printf_line("Fin\n");

            constexpr uint8_t kKeyAmpRegs[9] = {0x00, 0x01, 0x02, 0x03, 0x04,
                                                0x05, 0x06, 0x10, 0x11};
            for (size_t i = 0; i < sizeof(kKeyAmpRegs); ++i) {
                uint8_t v0 = 0xFF;
                uint8_t v1 = 0xFF;
                if (services_.amps != nullptr) {
                    services_.amps->read_register(amp::AmpIndex::kAmp0, kKeyAmpRegs[i], &v0);
                    services_.amps->read_register(amp::AmpIndex::kAmp1, kKeyAmpRegs[i], &v1);
                }
                out.printf_line("%u, %u, %u\n", static_cast<unsigned>(i), v0, v1);
            }
            out.printf_line("Fin\n");
            return ESP_OK;
        }

        case 10: {  // Réglage des délais audio (canal 0..2 -> cellule 1..3, ou 4 -> tout réappliquer)
            if (services_.audio == nullptr) {
                return ESP_ERR_INVALID_STATE;
            }
            if (cmd.select >= 0 && cmd.select <= 2) {
                const float clamped = std::clamp(cmd.value, 0.0f, 280.0f);
                esp_err_t err = services_.audio->set_delay_ms(
                    static_cast<uint8_t>(cmd.select + 1), clamped);
                out.printf_line("Delay ch%ld = %.1f ms\n",
                                static_cast<long>(cmd.select), static_cast<double>(clamped));
                return err;
            }
            if (cmd.select == 4) {
                esp_err_t err = services_.audio->set_delay_ms(4, 0.0f);
                out.printf_line("Delay all reapplied\n");
                return err;
            }
            record_err();
            out.printf_line("ERR: Canal delai invalide: %ld (0..2)\n",
                            static_cast<long>(cmd.select));
            return ESP_ERR_INVALID_ARG;
        }

        case 11: {  // Test de présence (Ping) + identification variante matérielle (TFT / LCD)
#if defined(CONFIG_DSPROAMP_HW_TFT_TOUCH)
            out.printf_line("AdauAmp:TFT\n");
#elif defined(CONFIG_DSPROAMP_HW_LCD_2X16)
            out.printf_line("AdauAmp:LCD\n");
#else
            out.printf_line("AdauAmp\n");
#endif
            return ESP_OK;
        }

        case 12: {  // Scan du bus I2C0
            std::vector<uint8_t> found;
            out.printf_line("Scanning I2C0\n");
            esp_err_t err = hal::i2c0().scan(&found);
            if (err == ESP_OK && !found.empty()) {
                for (uint8_t addr : found) {
                    out.printf_line("I2C device found at address 0x%02X\n", addr);
                }
            } else {
                out.printf_line("No I2C devices found\n");
            }
            out.printf_line("Scan I2C0 done (%u)\n", static_cast<unsigned>(found.size()));
            return err;
        }

        case 13: {  // Reset erreurs OCE des amplis via SPKR_SD
            if (services_.amps == nullptr) {
                return ESP_ERR_INVALID_STATE;
            }
            esp_err_t err = services_.amps->reset_oce_error_all();
            out.printf_line("OCE reset OK\n");
            return err;
        }

        case 14: {  // Requête état & métadonnées Bluetooth ; 14,1 lecture/pause, 14,2 suivant, 14,3 précédent
            if (cmd.module >= 1 && cmd.module <= 3) {
                if (services_.bt == nullptr || !services_.bt->is_a2dp_connected()) {
                    out.printf_line("BT:ERR,NO_A2DP\n");
                    return ESP_ERR_INVALID_STATE;
                }
                esp_err_t err = (cmd.module == 1) ? services_.bt->avrcp_play_pause()
                              : (cmd.module == 2) ? services_.bt->avrcp_next()
                                                  : services_.bt->avrcp_prev();
                out.printf_line("BT:AVRCP,%ld,%s\n", static_cast<long>(cmd.module),
                                err == ESP_OK ? "OK" : esp_err_to_name(err));
                return err;
            }
            char bt_name[52] = CONFIG_DSPROAMP_BT_DEFAULT_NAME;
            if (services_.config != nullptr) {
                SemaphoreHandle_t mtx = services_.config->mutex();
                if (mtx == nullptr || xSemaphoreTake(mtx, pdMS_TO_TICKS(30)) == pdTRUE) {
                    const auto &cfg = services_.config->config();
                    if (cfg.bt_name[0] != '\0') {
                        std::snprintf(bt_name, sizeof(bt_name), "%.50s", cfg.bt_name);
                    }
                    if (mtx != nullptr) {
                        xSemaphoreGive(mtx);
                    }
                }
            }
            bt::BtMetadata meta{};
            bool a2dp = false;
            if (services_.bt != nullptr) {
                services_.bt->get_metadata(meta);
                a2dp = services_.bt->is_a2dp_connected();
            }
            out.printf_line("BT:%.50s|A2DP:%d|PLAY:%d|TITLE:%.63s|ARTIST:%.63s|ALBUM:%.63s\n",
                            bt_name,
                            a2dp ? 1 : 0,
                            meta.playing ? 1 : 0,
                            meta.title[0] ? meta.title : "None",
                            meta.artist[0] ? meta.artist : "None",
                            meta.album[0] ? meta.album : "None");
            return ESP_OK;
        }

        case 15: {  // Émission d'une commande DUODECA vers les clients Bluetooth connectés
            if (services_.bt == nullptr) {
                return ESP_ERR_INVALID_STATE;
            }
            char frame[96];
            const int flen = std::snprintf(
                frame, sizeof(frame), "DUODECA: %ld,%ld,%.2f\n",
                static_cast<long>(cmd.module),
                static_cast<long>(cmd.select),
                static_cast<double>(cmd.value));
            if (flen <= 0) {
                return ESP_FAIL;
            }
            const size_t n = std::min(static_cast<size_t>(flen), sizeof(frame) - 1);

            bool sent_any = false;
            if (services_.bt->is_ble_connected()) {
                if (services_.bt->send_ble_notify(
                        reinterpret_cast<const uint8_t *>(frame), n) == ESP_OK) {
                    sent_any = true;
                }
            }
            if (services_.bt->is_spp_connected()) {
                if (services_.bt->send_spp(
                        reinterpret_cast<const uint8_t *>(frame), n) == ESP_OK) {
                    sent_any = true;
                }
            }

            if (channel == CommandChannel::Uart || !sent_any) {
                out.printf_line(sent_any ? "BT TX OK\n" : "BT TX: no client\n");
            }
            return sent_any ? ESP_OK : ESP_ERR_INVALID_STATE;
        }

        default:
            record_err();
            out.printf_line("ERR: Type invalide: %ld (1..15)\n",
                            static_cast<long>(cmd.type));
            return ESP_ERR_INVALID_ARG;
    }
}

void CommandDispatcher::persist_amp_registers() {
    if (services_.config == nullptr || services_.amps == nullptr) {
        return;
    }
    uint8_t cached[2][amp::kRegCount]{};
    services_.amps->get_cached_registers(cached);
    // Les bits de mute (0x03 bits 0-1) ne sont pas mémorisés : l'ampli redémarre toujours audible
    for (auto &chip : cached) {
        chip[static_cast<size_t>(amp::Register::VolumeCtrlCfg)] &= static_cast<uint8_t>(~0x03U);
    }
    SemaphoreHandle_t mtx = services_.config->mutex();
    if (mtx == nullptr || xSemaphoreTake(mtx, pdMS_TO_TICKS(50)) == pdTRUE) {
        std::memcpy(services_.config->config().amp_regs, cached, sizeof(cached));
        services_.config->mark_dirty(cfg::SaveMask::AmpRegs);
        if (mtx != nullptr) {
            xSemaphoreGive(mtx);
        }
    }
}

namespace {
// Registres TAS5760M modifiables par AMP:REG (0x00 identifiant et 0x08 défauts : lecture seule)
constexpr uint8_t kAmpWritableRegs[] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x10, 0x11};

bool amp_reg_writable(long reg) {
    return std::find(std::begin(kAmpWritableRegs), std::end(kAmpWritableRegs), reg) !=
           std::end(kAmpWritableRegs);
}

bool parse_long(const char *&p, long &out) {
    while (*p == ' ' || *p == ',') {
        ++p;
    }
    char *end = nullptr;
    out = std::strtol(p, &end, 0);  // décimal ou 0x..
    if (end == p) {
        return false;
    }
    p = end;
    return true;
}
}  // namespace

esp_err_t CommandDispatcher::handle_amp_line(CommandChannel channel, const char *line) {
    ReplyWriter out(channel, services_.bt);
    if (services_.amps == nullptr) {
        out.printf_line("AMP:ERR,SERVICE_UNAVAILABLE\n");
        return ESP_ERR_INVALID_STATE;
    }
    const bool is_read = starts_with_ci_prefix(line, "AMP:READ");
    const bool is_write = starts_with_ci_prefix(line, "AMP:REG");
    if (!is_read && !is_write) {
        out.printf_line("AMP:ERR,UNKNOWN_COMMAND\n");
        return ESP_ERR_INVALID_ARG;
    }
    const char *p = line + (is_read ? 8 : 7);
    long chip = -1;
    if (!parse_long(p, chip) || chip < 0 || chip > 1) {
        out.printf_line("AMP:ERR,BAD_CHIP\n");
        return ESP_ERR_INVALID_ARG;
    }
    const auto amp_idx = static_cast<amp::AmpIndex>(chip);
    if (!services_.amps->is_present(amp_idx)) {
        out.printf_line("AMP:ERR,NOT_PRESENT,%ld\n", chip);
        return ESP_ERR_NOT_FOUND;
    }

    if (is_write) {
        long reg = -1;
        long val = -1;
        if (!parse_long(p, reg) || !parse_long(p, val) || val < 0 || val > 0xFF) {
            out.printf_line("AMP:ERR,BAD_ARGS\n");
            return ESP_ERR_INVALID_ARG;
        }
        if (!amp_reg_writable(reg)) {
            out.printf_line("AMP:ERR,READ_O\nY,0x%02lX\n", reg);
            return ESP_ERR_INVALID_ARG;
        }
        esp_err_t err = services_.amps->write_register(amp_idx, static_cast<uint8_t>(reg),
                                                       static_cast<uint8_t>(val));
        if (err != ESP_OK) {
            out.printf_line("AMP:ERR,I2C,%s\n", esp_err_to_name(err));
            return err;
        }
        persist_amp_registers();
        out.printf_line("AMP:OK,%ld,0x%02lX,0x%02lX\n", chip, reg, val);
        post_event("EVT:STATE");
        return ESP_OK;
    }

    // AMP:READ,<puce> : les 18 registres relus sur le bus, en hexadécimal
    char hex[amp::kRegCount * 2 + 1] = {};
    for (uint8_t reg = 0; reg < amp::kRegCount; ++reg) {
        uint8_t v = 0;
        if (services_.amps->read_register(amp_idx, reg, &v) != ESP_OK) {
            out.printf_line("AMP:ERR,I2C_READ,0x%02X\n", reg);
            return ESP_FAIL;
        }
        std::snprintf(hex + 2 * reg, 3, "%02X", v);
    }
    out.printf_line("AMP:REGS,%ld,%s\n", chip, hex);
    return ESP_OK;
}

}  // namespace dsproamp::protocol
