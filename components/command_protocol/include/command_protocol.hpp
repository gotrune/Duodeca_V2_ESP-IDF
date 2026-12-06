#pragma once

#include <cstddef>
#include <cstdint>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "line_assembler.hpp"

namespace dsproamp::audio {
class AudioManager;
}
namespace dsproamp::amp {
class Tas5760mAmp;
}
namespace dsproamp::dsp {
class Adau1701Dsp;
}
namespace dsproamp::dspmap {
class DspMapService;
}
namespace dsproamp::bt {
class BtSubsystem;
}
namespace dsproamp::cfg {
class ConfigManager;
}
namespace dsproamp::ui {
class DisplayUi;
}

namespace dsproamp::protocol {

enum class CommandChannel : uint8_t {
    Uart = 0,
    BleNus = 1,
    BtSpp = 2,
};

enum class CommandKind : uint8_t {
    Unknown = 0,
    NumericCsv,
    BtName,
};

struct ParsedCommand {
    CommandKind kind = CommandKind::Unknown;
    int32_t type = 0;
    int32_t module = 0;
    int32_t select = 0;
    float value = 0.0f;
    char text_arg[64] = {};
};

struct CommandMessage {
    CommandChannel source_channel = CommandChannel::Uart;
    /** Ligne reçue trop longue (ignorée) : le répartiteur répond une erreur, payload vide. */
    bool line_too_long = false;
    char payload[124] = {};
};

static_assert(sizeof(CommandMessage) <= 128, "CommandMessage must fit in 128-byte queue slot");

struct CommandServices {
    audio::AudioManager *audio = nullptr;
    amp::Tas5760mAmp *amps = nullptr;
    dsp::Adau1701Dsp *dsp = nullptr;
    dspmap::DspMapService *dsp_map = nullptr;
    bt::BtSubsystem *bt = nullptr;
    cfg::ConfigManager *config = nullptr;
    ui::DisplayUi *display = nullptr;
    QueueHandle_t command_queue = nullptr;
};

struct CommandStats {
    uint32_t uart_cmds = 0;
    uint32_t ble_cmds = 0;
    uint32_t spp_cmds = 0;
    uint32_t errors = 0;
    bool task_running = false;
};

/**
 * @brief Parseur unifié du protocole DUODECA (CSV "type,module,select,val", "DUODECA:", "BTNAME=").
 */
class CommandParser {
public:
    static bool parse(const char *line, ParsedCommand &out_cmd);
};

/**
 * @brief Routeur de commandes DUODECA (types 1 à 15) vers Audio / DSP / Amplis / BT / NVS
 *        avec lecteur UART0 RX et tâche FreeRTOS dédiée.
 */
class CommandDispatcher {
public:
    CommandDispatcher() = default;
    ~CommandDispatcher();

    CommandDispatcher(const CommandDispatcher &) = delete;
    CommandDispatcher &operator=(const CommandDispatcher &) = delete;

    void attach_services(const CommandServices &services);
    esp_err_t start_task(BaseType_t core_id = 1, UBaseType_t priority = 8);
    esp_err_t stop_task();
    bool is_running() const { return task_handle_ != nullptr; }
    CommandStats get_stats() const;

    esp_err_t process_line(CommandChannel channel, const char *line);
    /** Répond "ERR: Ligne trop longue" sur le canal (ligne ignorée par l'assembleur). */
    void report_line_too_long(CommandChannel channel);
    esp_err_t dispatch(CommandChannel channel, const ParsedCommand &cmd);

    /**
     * @brief Publie un événement asynchrone vers toutes les applis connectées (UART, SPP,
     *        BLE), par ex. "EVT:FS,3". Non bloquant, appelable depuis n'importe quelle tâche.
     */
    void post_event(const char *line);

private:
    struct EventMsg {
        char line[48] = {};
    };

    static void task_entry(void *arg);
    void task_loop();
    void handle_message(const CommandMessage &msg);
    /** File pleine côté Bluetooth : répond "ERR: Ampli occupe" au client concerné. */
    void report_dropped_commands();
    void init_uart_console();
    void poll_uart_rx();
    void drain_events();
    void broadcast(const char *line);

    static void audio_event_cb(const char *line, void *ctx);
    static void config_change_cb(uint32_t mask, void *ctx);

    /** AMP:READ,<puce> / AMP:REG,<puce>,<registre>,<valeur> (registres TAS5760M, liste blanche). */
    esp_err_t handle_amp_line(CommandChannel channel, const char *line);
    /** Recopie le cache des registres TAS5760M dans la configuration (NVS). */
    void persist_amp_registers();

    QueueHandle_t event_queue_ = nullptr;
    volatile bool state_event_pending_ = false;
    int64_t last_state_event_ms_ = 0;

    CommandServices services_{};
    TaskHandle_t task_handle_ = nullptr;
    volatile bool stop_requested_ = false;
    mutable portMUX_TYPE stats_lock_ = portMUX_INITIALIZER_UNLOCKED;
    CommandStats stats_{};

    LineAssembler uart_lines_{};
    bool uart_driver_ready_ = false;
};

}  // namespace dsproamp::protocol
