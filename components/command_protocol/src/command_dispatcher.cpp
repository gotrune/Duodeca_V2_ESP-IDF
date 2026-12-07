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
#include "ui_action.hpp"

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

esp_err_t CommandDispatcher::handle_proto_line(CommandChannel channel, const char *line) {
    const char *arg = line + 6;  // après « PROTO: »
    char *end = nullptr;
    const long v = std::strtol(arg, &end, 10);
    ReplyWriter out(channel, services_.bt);
    if (end == arg || (*end != '\0' && *end != ' ' && *end != '\r') || v < 1) {
        out.printf_line("PROTO:ERR,BAD_ARGS\n");
        return ESP_ERR_INVALID_ARG;
    }
    const int version = (v >= kProtocolVersion) ? kProtocolVersion : 1;
    const auto i = static_cast<size_t>(channel);
    if (i < 3) {
        proto_v2_[i] = (version >= 2);
    }
    out.printf_line("PROTO:OK,%d\n", version);
    return ESP_OK;
}

void CommandDispatcher::send_ack(CommandChannel channel, long type, esp_err_t err, const char *code) {
    if (!is_v2(channel)) {
        return;
    }
    ReplyWriter out(channel, services_.bt);
    if (err == ESP_OK) {
        out.printf_line("ACK:%ld,OK\n", type);
    } else {
        out.printf_line("ACK:%ld,ERR,%s\n", type, (code != nullptr) ? code : esp_err_to_name(err));
    }
}

void CommandDispatcher::forget_disconnected_channels() {
    if (services_.bt == nullptr) {
        return;
    }
    if (!services_.bt->is_ble_connected()) {
        proto_v2_[static_cast<size_t>(CommandChannel::BleNus)] = false;
    }
    if (!services_.bt->is_spp_connected()) {
        proto_v2_[static_cast<size_t>(CommandChannel::BtSpp)] = false;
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

void CommandDispatcher::report_dropped_commands() {
    if (services_.bt == nullptr) {
        return;
    }
    for (const CommandChannel ch : {CommandChannel::BleNus, CommandChannel::BtSpp}) {
        const uint32_t n = bt::BtSubsystem::take_dropped_commands(static_cast<uint8_t>(ch));
        if (n == 0) {
            continue;
        }
        taskENTER_CRITICAL(&stats_lock_);
        stats_.errors += n;
        taskEXIT_CRITICAL(&stats_lock_);
        ReplyWriter out(ch, services_.bt);
        out.printf_line("ERR: Ampli occupe - %lu commande(s) ignoree(s), a renvoyer\n",
                        static_cast<unsigned long>(n));
        out.flush();
    }
}

void CommandDispatcher::execute_ui_action(const CommandMessage &msg) {
    UiAction a;
    std::memcpy(&a, msg.payload, sizeof(a));
    local_action_ = true;
    switch (a.kind) {
        case UiActionKind::VolumeBalance:
            if (services_.audio != nullptr) services_.audio->set_volume_balance(a.a, a.b);
            break;
        case UiActionKind::EqBand:
            if (services_.audio != nullptr) services_.audio->apply_eq_band(a.index, a.band);
            break;
        case UiActionKind::Source:
            if (services_.audio != nullptr) services_.audio->select_source(static_cast<audio::AudioSource>(a.index));
            break;
        case UiActionKind::Delay:
            if (services_.audio != nullptr) services_.audio->set_delay_ms(a.index, a.a);
            break;
        case UiActionKind::SampleRate:
            if (services_.audio != nullptr) {
                services_.audio->select_sample_rate(static_cast<audio::SampleRate>(a.index), false);
            }
            break;
        case UiActionKind::AnalogVolume:
            if (services_.audio != nullptr) services_.audio->set_analog_volume_db(a.index, a.a);
            break;
        case UiActionKind::AmpGain:
            if (services_.amps != nullptr) {
                services_.amps->set_gain(static_cast<uint8_t>(a.a), a.flag != 0, static_cast<amp::AmpIndex>(a.index));
                persist_amp_registers();
            }
            break;
        case UiActionKind::AmpPwm:
            if (services_.amps != nullptr) {
                services_.amps->set_pwm_mode(static_cast<uint8_t>(a.a));
                persist_amp_registers();
            }
            break;
        case UiActionKind::AmpResetOce:
            if (services_.amps != nullptr) services_.amps->reset_oce_error_all();
            break;
        case UiActionKind::CtrlSet:
            if (services_.dsp_map != nullptr) services_.dsp_map->ctrl_set(a.id, a.a);
            break;
    }
    local_action_ = false;
}

void CommandDispatcher::handle_message(const CommandMessage &msg) {
    if (msg.is_ui_action) {
        execute_ui_action(msg);
    } else if (msg.line_too_long) {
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
        report_dropped_commands();
        forget_disconnected_channels();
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
    // Les actions de l'écran passent aussi par cette tâche : elles, on les notifie.
    if (self->task_handle_ != nullptr && xTaskGetCurrentTaskHandle() == self->task_handle_ &&
        !self->local_action_) {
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

    // Choix du protocole : PROTO:2 (structuré, lignes ACK) / PROTO:1 (historique)
    if (starts_with_ci_prefix(line, "PROTO:")) {
        return handle_proto_line(channel, line);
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

        {
            ReplyWriter out(channel, services_.bt);
            out.printf_line("ERR: Commande inconnue: %.80s\n", line);
        }
        send_ack(channel, 0, ESP_ERR_INVALID_ARG, "PARSE");
        return ESP_ERR_INVALID_ARG;
    }

    const esp_err_t err = dispatch(channel, cmd);
    send_ack(channel, (cmd.kind == CommandKind::BtName) ? 0 : static_cast<long>(cmd.type), err,
             (cmd.kind == CommandKind::BtName) ? "BTNAME" : nullptr);
    if (err == ESP_OK && is_bt_channel(channel) && is_setting_modification(cmd) &&
        services_.display != nullptr) {
        services_.display->wake_screen();
    }
    return err;
}

/**
 * @brief Contexte passé aux gestionnaires de commandes : services, canal d'origine et réponse.
 */
struct CommandDispatcher::HandlerCtx {
    CommandDispatcher &self;
    const CommandServices &svc;
    ReplyWriter &out;
    CommandChannel channel;

    void record_err() {
        taskENTER_CRITICAL(&self.stats_lock_);
        ++self.stats_.errors;
        taskEXIT_CRITICAL(&self.stats_lock_);
    }
};

// nom Bluetooth (BTNAME=)
esp_err_t CommandDispatcher::cmd_bt_name(HandlerCtx &ctx, const ParsedCommand &cmd) {
    const size_t n = std::strlen(cmd.text_arg);
    if (n == 0) {
        ctx.record_err();
        ctx.out.printf_line("Nom Bluetooth vide - commande ignoree\n");
        return ESP_ERR_INVALID_ARG;
    }
    if (n > 50) {
        ctx.record_err();
        ctx.out.printf_line("Nom Bluetooth trop long (max 50 caracteres)\n");
        return ESP_ERR_INVALID_ARG;
    }

    bool changed = false;
    if (ctx.svc.config != nullptr) {
        ctx.svc.config->update(cfg::SaveMask::BtName, [&](cfg::AppConfig &c) {
            changed = (std::strcmp(c.bt_name, cmd.text_arg) != 0);
            std::snprintf(c.bt_name, sizeof(c.bt_name), "%.50s", cmd.text_arg);
        });
    }

    ctx.out.printf_line("Nom Bluetooth modifie: %.50s\n", cmd.text_arg);
    ctx.out.flush();

    if (changed && ctx.svc.bt != nullptr) {
        ctx.svc.bt->restart_with_name(cmd.text_arg);
    }
    if (ctx.svc.display != nullptr) {
        ctx.svc.display->force_redraw();
    }
    return ESP_OK;
}

// Sélection de la source audio : 1,source,0,0
esp_err_t CommandDispatcher::cmd_source(HandlerCtx &ctx, const ParsedCommand &cmd) {
    if (cmd.module < 0 || cmd.module > 3) {
        ctx.record_err();
        ctx.out.printf_line("ERR: Source invalide: %ld (0..3)\n",
                        static_cast<long>(cmd.module));
        return ESP_ERR_INVALID_ARG;
    }
    if (ctx.svc.audio == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    const auto src = static_cast<audio::AudioSource>(cmd.module);
    esp_err_t err = ctx.svc.audio->select_source(src);
    ctx.out.printf_line("Source: %s (%ld)\n",
                    audio::AudioManager::source_name(src),
                    static_cast<long>(cmd.module));
    return err;
}

// Volume / Balance / Veille / Volume analogique DSP
esp_err_t CommandDispatcher::cmd_volume(HandlerCtx &ctx, const ParsedCommand &cmd) {
    float cur_vol = -20.0f;
    float cur_bal = 0.0f;
    if (ctx.svc.config != nullptr) {
        ctx.svc.config->read([&](const cfg::AppConfig &c) {
            cur_vol = c.volume_general_db;
            cur_bal = c.balance_db;
        });
    }

    if (cmd.module == 1) {
        if (ctx.svc.audio == nullptr) {
            return ESP_ERR_INVALID_STATE;
        }
        const float vol = std::clamp(cmd.value, -103.5f, 24.0f);
        esp_err_t err = ctx.svc.audio->set_volume_balance(vol, cur_bal);
        ctx.out.printf_line("Volume: %.1f dB\n", static_cast<double>(vol));
        return err;
    }
    if (cmd.module == 2) {
        if (ctx.svc.audio == nullptr) {
            return ESP_ERR_INVALID_STATE;
        }
        const float bal = std::clamp(cmd.value, -24.0f, 24.0f);
        esp_err_t err = ctx.svc.audio->set_volume_balance(cur_vol, bal);
        ctx.out.printf_line("Balance: %.1f dB\n", static_cast<double>(bal));
        return err;
    }
    if (cmd.module == 3) {
        if (ctx.svc.amps == nullptr) {
            return ESP_ERR_INVALID_STATE;
        }
        const bool sleep = (cmd.select != 0);
        esp_err_t err = ctx.svc.amps->set_sleep(sleep);
        ctx.out.printf_line("Sleep: %d\n", sleep ? 1 : 0);
        return err;
    }
    if (cmd.module == 4) {
        if (ctx.svc.audio == nullptr) {
            return ESP_ERR_INVALID_STATE;
        }
        if (cmd.select < 1 || cmd.select > 3) {
            ctx.record_err();
            ctx.out.printf_line("ERR: Select vol analogique invalide: %ld (1..3)\n",
                            static_cast<long>(cmd.select));
            return ESP_ERR_INVALID_ARG;
        }
        const float gdb = std::clamp(cmd.value, -80.0f, 24.0f);
        // Via AudioManager : valeur mémorisée (NVS) et partagée avec l'écran de l'ampli
        esp_err_t err = ctx.svc.audio->set_analog_volume_db(
            static_cast<uint8_t>(cmd.select), gdb);
        ctx.out.printf_line("Vol analogique: %.1f dB\n", static_cast<double>(gdb));
        return err;
    }

    if (cmd.module == 5) {  // Mute : 2,5,0,1 coupe / 2,5,0,0 rétablit
        if (ctx.svc.audio == nullptr) {
            return ESP_ERR_INVALID_STATE;
        }
        const bool muted = std::lround(cmd.value) != 0;
        esp_err_t err = ctx.svc.audio->set_mute(muted);
        ctx.out.printf_line("Mute: %d\n", muted ? 1 : 0);
        return err;
    }

    ctx.record_err();
    ctx.out.printf_line("ERR: Module Type 2 invalide: %ld (1..5)\n",
                    static_cast<long>(cmd.module));
    return ESP_ERR_INVALID_ARG;
}

// Modification d'une bande EQ (1..18)
esp_err_t CommandDispatcher::cmd_eq_band(HandlerCtx &ctx, const ParsedCommand &cmd) {
    if (cmd.module < 1 || cmd.module >= static_cast<int32_t>(dsp::kNumEqBands)) {
        ctx.record_err();
        ctx.out.printf_line("ERR: Bande EQ invalide: %ld (1..18)\n",
                        static_cast<long>(cmd.module));
        return ESP_ERR_INVALID_ARG;
    }
    if (cmd.select < 1 || cmd.select > 8) {
        ctx.record_err();
        ctx.out.printf_line("ERR: Parametre EQ invalide: %ld (1..8)\n",
                        static_cast<long>(cmd.select));
        return ESP_ERR_INVALID_ARG;
    }
    if (ctx.svc.audio == nullptr || ctx.svc.config == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }

    dsp::EqBandConfig band{};
    if (!ctx.svc.config->read([&](const cfg::AppConfig &c) { band = c.eq_bands[cmd.module]; })) {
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

    esp_err_t err = ctx.svc.audio->apply_eq_band(
        static_cast<uint8_t>(cmd.module), band);
    ctx.out.printf_line("EQ band %ld param %ld = %.2f\n",
                    static_cast<long>(cmd.module),
                    static_cast<long>(cmd.select),
                    static_cast<double>(cmd.value));
    return err;
}

// Réinitialisation usine complète : 4,0,0,0
esp_err_t CommandDispatcher::cmd_factory_reset(HandlerCtx &ctx, const ParsedCommand &cmd) {
    if (cmd.module != 0 || cmd.select != 0 || std::fabs(cmd.value) > 0.001f) {
        ctx.record_err();
        ctx.out.printf_line("ERR: Syntaxe Type 4 attendue: 4,0,0,0\n");
        return ESP_ERR_INVALID_ARG;
    }
    if (ctx.svc.config == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }

    char old_bt[52] = {};
    ctx.svc.config->read(
        [&](const cfg::AppConfig &c) { std::snprintf(old_bt, sizeof(old_bt), "%.50s", c.bt_name); });

    esp_err_t err = ctx.svc.config->factory_reset();
    if (err != ESP_OK) {
        ctx.out.printf_line("ERR: Factory reset NVS echoue (%s)\n", esp_err_to_name(err));
        return err;
    }

    cfg::AppConfig def_cfg{};
    ctx.svc.config->snapshot(def_cfg);

    if (ctx.svc.amps != nullptr) {
        ctx.svc.amps->apply_config(def_cfg.amp_regs);
    }
    if (ctx.svc.audio != nullptr) {
        ctx.svc.audio->select_sample_rate(
            static_cast<audio::SampleRate>(def_cfg.framerate), false);
        ctx.svc.audio->apply_all_eq_bands();
        ctx.svc.audio->set_volume_balance(def_cfg.volume_general_db, def_cfg.balance_db);
        ctx.svc.audio->select_source(static_cast<audio::AudioSource>(def_cfg.src));
    }
    if (ctx.svc.amps != nullptr) {
        uint8_t cached[2][amp::kRegCount]{};
        ctx.svc.amps->get_cached_registers(cached);
        ctx.svc.config->update(cfg::SaveMask::None, [&](cfg::AppConfig &c) {
            std::memcpy(c.amp_regs, cached, sizeof(cached));
        });
    }
    ctx.svc.config->save_all_now();

    if (ctx.svc.display != nullptr) {
        ctx.svc.display->wake_screen();
        ctx.svc.display->set_theme(static_cast<ui::ThemeId>(def_cfg.lcd.theme_id));
        ctx.svc.display->touch().set_calibration(def_cfg.touch_cal.cal_data);
#if defined(CONFIG_DSPROAMP_HW_TFT_TOUCH)
        hal::GpioCtrl::set_backlight(def_cfg.lcd.brightness);
#endif
        ctx.svc.display->force_redraw();
    }

    ctx.out.printf_line("Factory reset OK\n");
    ctx.out.flush();

    if (ctx.svc.bt != nullptr && std::strcmp(old_bt, def_cfg.bt_name) != 0) {
        ctx.svc.bt->restart_with_name(def_cfg.bt_name);
    }
    return ESP_OK;
}

// Dump complet des 18 registres des deux amplificateurs
esp_err_t CommandDispatcher::cmd_amp_dump(HandlerCtx &ctx, const ParsedCommand &cmd) {
    if (ctx.svc.amps == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    amp::RegDump dump{};
    esp_err_t err = ctx.svc.amps->read_all_registers(dump);
    for (size_t i = 0; i < amp::kRegCount; ++i) {
        ctx.out.printf_line(ctx.self.is_v2(ctx.channel) ? "AMPDUMP:%u,%u,%u\n"
                                                     : "Reg 0x%02X | AMP0: 0x%02X | AMP1: 0x%02X\n",
                        static_cast<unsigned>(i),
                        dump.amp0[i], dump.amp1[i]);
    }
    return err;
}

// Affichage brut des registres amplis (module=0) ou CoreReg DSP (module=1)
esp_err_t CommandDispatcher::cmd_raw_registers(HandlerCtx &ctx, const ParsedCommand &cmd) {
    if (cmd.module == 0) {
        if (ctx.svc.amps == nullptr) {
            return ESP_ERR_INVALID_STATE;
        }
        const uint8_t reg =
            (cmd.select > 0 && cmd.select < static_cast<int32_t>(amp::kRegCount))
                ? static_cast<uint8_t>(cmd.select)
                : static_cast<uint8_t>(amp::Register::Fault);
        uint8_t v0 = 0xFF;
        uint8_t v1 = 0xFF;
        ctx.svc.amps->read_register(amp::AmpIndex::kAmp0, reg, &v0);
        ctx.svc.amps->read_register(amp::AmpIndex::kAmp1, reg, &v1);
        char b0[9];
        char b1[9];
        format_binary_u8(v0, b0);
        format_binary_u8(v1, b1);
        if (ctx.self.is_v2(ctx.channel)) {
            ctx.out.printf_line("AMPBIN:%u,%u,%u\n", static_cast<unsigned>(reg), v0, v1);
        } else {
            ctx.out.printf_line("%s %s\n", b0, b1);
        }
        return ESP_OK;
    }
    if (cmd.module == 1) {
        if (ctx.svc.dsp == nullptr) {
            return ESP_ERR_INVALID_STATE;
        }
        uint8_t core[2] = {0xFF, 0xFF};
        esp_err_t err = ctx.svc.dsp->read_register(dsp::kCoreRegAddr, core, sizeof(core));
        ctx.out.printf_line(ctx.self.is_v2(ctx.channel) ? "COREREG:%02X%02X\n" : "CoreReg: 0x%02X%02X\n",
                            core[0], core[1]);
        return err;
    }
    ctx.record_err();
    ctx.out.printf_line("ERR: Module Type 6 invalide: %ld (0..1)\n",
                    static_cast<long>(cmd.module));
    return ESP_ERR_INVALID_ARG;
}

// Bascule STM32 BOOT0 pour DFU
esp_err_t CommandDispatcher::cmd_stm32_boot0(HandlerCtx &ctx, const ParsedCommand &cmd) {
    esp_err_t err = hal::GpioCtrl::toggle_stm32_boot0();
    ctx.out.printf_line(ctx.self.is_v2(ctx.channel) ? "BOOT0:%d\n" : "%d\n",
                        hal::GpioCtrl::get_stm32_boot0() ? 1 : 0);
    return err;
}

// Paramétrage bas niveau TAS5760M & cadence audio
esp_err_t CommandDispatcher::cmd_low_level(HandlerCtx &ctx, const ParsedCommand &cmd) {
    if (cmd.module == 1) {
        if (ctx.svc.audio == nullptr) {
            return ESP_ERR_INVALID_STATE;
        }
        const long rate = std::lround(cmd.value);
        if (rate < 0 || rate > 3) {
            ctx.record_err();
            ctx.out.printf_line("ERR: Cadence invalide: %ld (0..3)\n", rate);
            return ESP_ERR_INVALID_ARG;
        }
        const auto sr = static_cast<audio::SampleRate>(rate);
        esp_err_t err = ctx.svc.audio->select_sample_rate(sr, false);
        if (err == ESP_ERR_NOT_SUPPORTED) {
            ctx.record_err();
            ctx.out.printf_line("ERR: Map trop lourde pour 96 kHz (%s refusee)\n",
                            audio::AudioManager::rate_name(sr));
            return err;
        }
        ctx.out.printf_line("Framerate: %s (%ld)\n",
                        audio::AudioManager::rate_name(sr), rate);
        return err;
    }

    if (ctx.svc.amps == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = ESP_OK;
    switch (cmd.module) {
        case 2: {  // Volume canal matériel 0..3 (AMP0-R, AMP0-L, AMP1-R, AMP1-L)
            if (cmd.select < 0 || cmd.select > 3) {
                ctx.record_err();
                ctx.out.printf_line("ERR: Canal ampli invalide: %ld (0..3)\n",
                                static_cast<long>(cmd.select));
                return ESP_ERR_INVALID_ARG;
            }
            const auto amp_idx = (cmd.select >= 2) ? amp::AmpIndex::kAmp1 : amp::AmpIndex::kAmp0;
            const bool left_ch = ((cmd.select % 2) != 0);
            err = ctx.svc.amps->set_volume_db(cmd.value, amp_idx, left_ch);
            break;
        }
        case 3: {
            const uint8_t g = static_cast<uint8_t>(
                std::clamp<long>(std::lround(cmd.value), 0, 3));
            err = ctx.svc.amps->set_gain(g, cmd.select != 0, amp::AmpIndex::kAmp0);
            break;
        }
        case 4: {
            const uint8_t g = static_cast<uint8_t>(
                std::clamp<long>(std::lround(cmd.value), 0, 3));
            err = ctx.svc.amps->set_gain(g, cmd.select != 0, amp::AmpIndex::kAmp1);
            break;
        }
        case 5: {
            const uint8_t m = static_cast<uint8_t>(
                std::clamp<long>(std::lround(cmd.value), 0, 7));
            err = ctx.svc.amps->set_pwm_mode(m);
            break;
        }
        case 6: {
            const auto amp_idx = (cmd.select == 1) ? amp::AmpIndex::kAmp1 : amp::AmpIndex::kAmp0;
            err = ctx.svc.amps->set_pbtl_mode(amp_idx, std::lround(cmd.value) != 0);
            break;
        }
        case 7: {
            const auto amp_idx = (cmd.select == 1) ? amp::AmpIndex::kAmp1 : amp::AmpIndex::kAmp0;
            err = ctx.svc.amps->set_channel_mode(amp_idx, std::lround(cmd.value) != 0);
            break;
        }
        default:
            ctx.record_err();
            ctx.out.printf_line("ERR: Module Type 8 invalide: %ld (1..7)\n",
                            static_cast<long>(cmd.module));
            return ESP_ERR_INVALID_ARG;
    }

    ctx.self.persist_amp_registers();

    ctx.out.printf_line("AMP cfg mod=%ld sel=%ld val=%.2f OK\n",
                    static_cast<long>(cmd.module),
                    static_cast<long>(cmd.select),
                    static_cast<double>(cmd.value));
    return err;
}

// Lecture complète de la configuration (readAll)
/**
 * readAll en protocole v2 : une ligne par donnée, préfixée par sa nature, puis « ACK:9,OK ».
 *   EQ:<bande 0..18>,<freq>,<gain>,<boost>,<Q>,<S>,<largeur>,<état>,<type>
 *   STATE:<volume>,<balance>,<source>,<fs>,<délai1>,<délai2>,<délai3>
 *   AVOL:<G>,<D>            (nan si la map n'a pas le rôle)
 *   MUTE:<muet>,<volume maître dans le DSP>
 *   AMPKEY:<indice 0..8>,<AMP0>,<AMP1>   (registres 0x00..0x06, 0x10, 0x11)
 */
esp_err_t CommandDispatcher::read_all_v2(HandlerCtx &ctx, const cfg::AppConfig &snap) {
    for (int i = 0; i < static_cast<int>(dsp::kNumEqBands); ++i) {
        const auto &b = snap.eq_bands[i];
        ctx.out.printf_line("EQ:%d,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%u,%u\n", i, static_cast<double>(b.freq),
                            static_cast<double>(b.gain), static_cast<double>(b.boost), static_cast<double>(b.Q),
                            static_cast<double>(b.S), static_cast<double>(b.bandwidth),
                            static_cast<unsigned>(b.state), static_cast<unsigned>(b.filter_type));
    }
    ctx.out.printf_line("STATE:%.2f,%.2f,%u,%u,%.1f,%.1f,%.1f\n", static_cast<double>(snap.volume_general_db),
                        static_cast<double>(snap.balance_db), static_cast<unsigned>(snap.src),
                        static_cast<unsigned>(snap.framerate), static_cast<double>(snap.delays_ms[0]),
                        static_cast<double>(snap.delays_ms[1]), static_cast<double>(snap.delays_ms[2]));
    float av[2] = {NAN, NAN};
    for (uint8_t ch = 0; ch < 2; ++ch) {
        if (ctx.svc.audio != nullptr) {
            ctx.svc.audio->analog_volume_db(ch, av[ch]);
        }
    }
    ctx.out.printf_line("AVOL:%.1f,%.1f\n", static_cast<double>(av[0]), static_cast<double>(av[1]));
    if (ctx.svc.audio != nullptr) {
        ctx.out.printf_line("MUTE:%d,%d\n", ctx.svc.audio->is_muted() ? 1 : 0,
                            ctx.svc.audio->master_volume_in_dsp() ? 1 : 0);
    }
    constexpr uint8_t kKeyAmpRegs[9] = {0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x10, 0x11};
    for (size_t i = 0; i < sizeof(kKeyAmpRegs); ++i) {
        uint8_t v0 = 0xFF;
        uint8_t v1 = 0xFF;
        if (ctx.svc.amps != nullptr) {
            ctx.svc.amps->read_register(amp::AmpIndex::kAmp0, kKeyAmpRegs[i], &v0);
            ctx.svc.amps->read_register(amp::AmpIndex::kAmp1, kKeyAmpRegs[i], &v1);
        }
        ctx.out.printf_line("AMPKEY:%u,%u,%u\n", static_cast<unsigned>(i), v0, v1);
    }
    return ESP_OK;
}

esp_err_t CommandDispatcher::cmd_read_all(HandlerCtx &ctx, const ParsedCommand &cmd) {
    if (ctx.svc.config == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    cfg::AppConfig snap{};
    if (!ctx.svc.config->snapshot(snap)) {
        return ESP_ERR_TIMEOUT;
    }

    if (ctx.self.is_v2(ctx.channel)) {
        return read_all_v2(ctx, snap);
    }

    for (int i = 0; i < static_cast<int>(dsp::kNumEqBands); ++i) {
        const auto &b = snap.eq_bands[i];
        ctx.out.printf_line("%d, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %u, %u\n",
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
    ctx.out.printf_line("Fin\n");

    // Délais au dixième de ms (précision des réglages de l'appli)
    ctx.out.printf_line("%.2f, %.2f, %u, %u, %.1f, %.1f, %.1f\n",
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
            if (ctx.svc.audio != nullptr) {
                ctx.svc.audio->analog_volume_db(ch, av[ch]);
            }
        }
        ctx.out.printf_line("avol, %.1f, %.1f\n", static_cast<double>(av[0]), static_cast<double>(av[1]));
    }
    // Mute et volume maître DSP (rôles 50/51) : ligne ignorée par les applis anciennes
    if (ctx.svc.audio != nullptr) {
        ctx.out.printf_line("mute, %d, %d\n", ctx.svc.audio->is_muted() ? 1 : 0,
                        ctx.svc.audio->master_volume_in_dsp() ? 1 : 0);
    }
    ctx.out.printf_line("Fin\n");

    constexpr uint8_t kKeyAmpRegs[9] = {0x00, 0x01, 0x02, 0x03, 0x04,
                                        0x05, 0x06, 0x10, 0x11};
    for (size_t i = 0; i < sizeof(kKeyAmpRegs); ++i) {
        uint8_t v0 = 0xFF;
        uint8_t v1 = 0xFF;
        if (ctx.svc.amps != nullptr) {
            ctx.svc.amps->read_register(amp::AmpIndex::kAmp0, kKeyAmpRegs[i], &v0);
            ctx.svc.amps->read_register(amp::AmpIndex::kAmp1, kKeyAmpRegs[i], &v1);
        }
        ctx.out.printf_line("%u, %u, %u\n", static_cast<unsigned>(i), v0, v1);
    }
    ctx.out.printf_line("Fin\n");
    return ESP_OK;
}

// Réglage des délais audio (canal 0..2 -> cellule 1..3, ou 4 -> tout réappliquer)
esp_err_t CommandDispatcher::cmd_delays(HandlerCtx &ctx, const ParsedCommand &cmd) {
    if (ctx.svc.audio == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    if (cmd.select >= 0 && cmd.select <= 2) {
        const float clamped = std::clamp(cmd.value, 0.0f, 280.0f);
        esp_err_t err = ctx.svc.audio->set_delay_ms(
            static_cast<uint8_t>(cmd.select + 1), clamped);
        ctx.out.printf_line("Delay ch%ld = %.1f ms\n",
                        static_cast<long>(cmd.select), static_cast<double>(clamped));
        return err;
    }
    if (cmd.select == 4) {
        esp_err_t err = ctx.svc.audio->set_delay_ms(4, 0.0f);
        ctx.out.printf_line("Delay all reapplied\n");
        return err;
    }
    ctx.record_err();
    ctx.out.printf_line("ERR: Canal delai invalide: %ld (0..2)\n",
                    static_cast<long>(cmd.select));
    return ESP_ERR_INVALID_ARG;
}

// Test de présence (Ping) + identification variante matérielle (TFT / LCD)
esp_err_t CommandDispatcher::cmd_ping(HandlerCtx &ctx, const ParsedCommand &cmd) {
#if defined(CONFIG_DSPROAMP_HW_TFT_TOUCH)
    ctx.out.printf_line("AdauAmp:TFT\n");
#elif defined(CONFIG_DSPROAMP_HW_LCD_2X16)
    ctx.out.printf_line("AdauAmp:LCD\n");
#else
    ctx.out.printf_line("AdauAmp\n");
#endif
    return ESP_OK;
}

// Scan du bus I2C0
esp_err_t CommandDispatcher::cmd_i2c_scan(HandlerCtx &ctx, const ParsedCommand &cmd) {
    std::vector<uint8_t> found;
    if (ctx.self.is_v2(ctx.channel)) {
        // v2 : « I2C:<adresse hex> » par périphérique, fin = ACK:12
        const esp_err_t err2 = hal::i2c0().scan(&found);
        for (uint8_t addr : found) {
            ctx.out.printf_line("I2C:%02X\n", addr);
        }
        return err2;
    }
    ctx.out.printf_line("Scanning I2C0\n");
    esp_err_t err = hal::i2c0().scan(&found);
    if (err == ESP_OK && !found.empty()) {
        for (uint8_t addr : found) {
            ctx.out.printf_line("I2C device found at address 0x%02X\n", addr);
        }
    } else {
        ctx.out.printf_line("No I2C devices found\n");
    }
    ctx.out.printf_line("Scan I2C0 done (%u)\n", static_cast<unsigned>(found.size()));
    return err;
}

// Reset erreurs OCE des amplis via SPKR_SD
esp_err_t CommandDispatcher::cmd_oce_reset(HandlerCtx &ctx, const ParsedCommand &cmd) {
    if (ctx.svc.amps == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t err = ctx.svc.amps->reset_oce_error_all();
    ctx.out.printf_line("OCE reset OK\n");
    return err;
}

// Requête état & métadonnées Bluetooth ; 14,1 lecture/pause, 14,2 suivant, 14,3 précédent
esp_err_t CommandDispatcher::cmd_bt_status(HandlerCtx &ctx, const ParsedCommand &cmd) {
    if (cmd.module >= 1 && cmd.module <= 3) {
        if (ctx.svc.bt == nullptr || !ctx.svc.bt->is_a2dp_connected()) {
            ctx.out.printf_line("BT:ERR,NO_A2DP\n");
            return ESP_ERR_INVALID_STATE;
        }
        esp_err_t err = (cmd.module == 1) ? ctx.svc.bt->avrcp_play_pause()
                      : (cmd.module == 2) ? ctx.svc.bt->avrcp_next()
                                          : ctx.svc.bt->avrcp_prev();
        ctx.out.printf_line("BT:AVRCP,%ld,%s\n", static_cast<long>(cmd.module),
                        err == ESP_OK ? "OK" : esp_err_to_name(err));
        return err;
    }
    char bt_name[52] = CONFIG_DSPROAMP_BT_DEFAULT_NAME;
    if (ctx.svc.config != nullptr) {
        ctx.svc.config->read([&](const cfg::AppConfig &c) {
            if (c.bt_name[0] != '\0') {
                std::snprintf(bt_name, sizeof(bt_name), "%.50s", c.bt_name);
            }
        });
    }
    bt::BtMetadata meta{};
    bool a2dp = false;
    if (ctx.svc.bt != nullptr) {
        ctx.svc.bt->get_metadata(meta);
        a2dp = ctx.svc.bt->is_a2dp_connected();
    }
    ctx.out.printf_line("BT:%.50s|A2DP:%d|PLAY:%d|TITLE:%.63s|ARTIST:%.63s|ALBUM:%.63s\n",
                    bt_name,
                    a2dp ? 1 : 0,
                    meta.playing ? 1 : 0,
                    meta.title[0] ? meta.title : "None",
                    meta.artist[0] ? meta.artist : "None",
                    meta.album[0] ? meta.album : "None");
    return ESP_OK;
}

// Émission d'une commande DUODECA vers les clients Bluetooth connectés
esp_err_t CommandDispatcher::cmd_bt_forward(HandlerCtx &ctx, const ParsedCommand &cmd) {
    if (ctx.svc.bt == nullptr) {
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
    if (ctx.svc.bt->is_ble_connected()) {
        if (ctx.svc.bt->send_ble_notify(
                reinterpret_cast<const uint8_t *>(frame), n) == ESP_OK) {
            sent_any = true;
        }
    }
    if (ctx.svc.bt->is_spp_connected()) {
        if (ctx.svc.bt->send_spp(
                reinterpret_cast<const uint8_t *>(frame), n) == ESP_OK) {
            sent_any = true;
        }
    }

    if (ctx.channel == CommandChannel::Uart || !sent_any) {
        ctx.out.printf_line(sent_any ? "BT TX OK\n" : "BT TX: no client\n");
    }
    return sent_any ? ESP_OK : ESP_ERR_INVALID_STATE;
}

// Table des commandes numériques DUODECA « type,module,select,valeur » (types 1..15)
const CommandDispatcher::CommandEntry CommandDispatcher::kCommandTable[] = {
    {1, "source audio", &CommandDispatcher::cmd_source},
    {2, "volume / balance / veille / mute", &CommandDispatcher::cmd_volume},
    {3, "bande EQ", &CommandDispatcher::cmd_eq_band},
    {4, "reset usine", &CommandDispatcher::cmd_factory_reset},
    {5, "dump registres TAS5760M", &CommandDispatcher::cmd_amp_dump},
    {6, "registre brut ampli / CoreReg DSP", &CommandDispatcher::cmd_raw_registers},
    {7, "bascule BOOT0 STM32", &CommandDispatcher::cmd_stm32_boot0},
    {8, "TAS5760M bas niveau & cadence", &CommandDispatcher::cmd_low_level},
    {9, "lecture complète (readAll)", &CommandDispatcher::cmd_read_all},
    {10, "délais", &CommandDispatcher::cmd_delays},
    {11, "ping / variante matérielle", &CommandDispatcher::cmd_ping},
    {12, "scan I2C0", &CommandDispatcher::cmd_i2c_scan},
    {13, "réarmement OCE", &CommandDispatcher::cmd_oce_reset},
    {14, "état Bluetooth / AVRCP", &CommandDispatcher::cmd_bt_status},
    {15, "relais vers les clients Bluetooth", &CommandDispatcher::cmd_bt_forward},
};

esp_err_t CommandDispatcher::dispatch(CommandChannel channel, const ParsedCommand &cmd) {
    ReplyWriter out(channel, services_.bt);
    HandlerCtx ctx{*this, services_, out, channel};

    if (cmd.kind == CommandKind::BtName) {
        return cmd_bt_name(ctx, cmd);
    }
    if (cmd.kind != CommandKind::NumericCsv) {
        ctx.record_err();
        out.printf_line("ERR: Commande non supportee\n");
        return ESP_ERR_INVALID_ARG;
    }
    for (const CommandEntry &e : kCommandTable) {
        if (e.type == cmd.type) {
            return e.fn(ctx, cmd);
        }
    }
    ctx.record_err();
    out.printf_line("ERR: Type invalide: %ld (1..15)\n", static_cast<long>(cmd.type));
    return ESP_ERR_INVALID_ARG;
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
    services_.config->update(cfg::SaveMask::AmpRegs,
                             [&](cfg::AppConfig &c) { std::memcpy(c.amp_regs, cached, sizeof(cached)); });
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
            out.printf_line("AMP:ERR,READ_ONLY,0x%02lX\n", reg);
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
