#pragma once

#include <cstddef>
#include <cstdint>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "line_assembler.hpp"
#include "protocol_types.hpp"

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
struct AppConfig;
}
namespace dsproamp::ui {
class DisplayUi;
}

namespace dsproamp::protocol {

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

    /**
     * Protocole structuré (v2), demandé par l'appli avec « PROTO:2 » (réponse « PROTO:OK,2 ») :
     * sur ce canal, chaque commande numérique « type,module,select,valeur » (et BTNAME=) se
     * termine par « ACK:<type>,OK » ou « ACK:<type>,ERR,<code esp_err> » après ses lignes
     * de réponse habituelles (inchangées). Une ligne illisible donne « ACK:0,ERR,PARSE ».
     * « PROTO:1 » revient au protocole historique. Le mode v2 d'un canal Bluetooth est oublié à la
     * déconnexion : les applis qui n'envoient pas PROTO:2 ne voient aucune ligne ACK.
     */
    static constexpr int kProtocolVersion = 2;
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
    /** Réglage demandé par l'écran (UiAction) : exécuté ici, seul écrivain de l'état audio. */
    void execute_ui_action(const CommandMessage &msg);
    /** Vrai pendant l'exécution d'une action de l'écran : les applis en sont notifiées (EVT:STATE). */
    bool local_action_ = false;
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

    // --- Gestionnaires de commandes (une fonction par type, table kCommandTable) ---
    struct HandlerCtx;
    using Handler = esp_err_t (*)(HandlerCtx &ctx, const ParsedCommand &cmd);
    struct CommandEntry {
        int32_t type;
        const char *name;
        Handler fn;
    };
    static const CommandEntry kCommandTable[];
    static esp_err_t read_all_v2(HandlerCtx &ctx, const cfg::AppConfig &snap);

    static esp_err_t cmd_bt_name(HandlerCtx &ctx, const ParsedCommand &cmd);
    static esp_err_t cmd_source(HandlerCtx &ctx, const ParsedCommand &cmd);
    static esp_err_t cmd_volume(HandlerCtx &ctx, const ParsedCommand &cmd);
    static esp_err_t cmd_eq_band(HandlerCtx &ctx, const ParsedCommand &cmd);
    static esp_err_t cmd_factory_reset(HandlerCtx &ctx, const ParsedCommand &cmd);
    static esp_err_t cmd_amp_dump(HandlerCtx &ctx, const ParsedCommand &cmd);
    static esp_err_t cmd_raw_registers(HandlerCtx &ctx, const ParsedCommand &cmd);
    static esp_err_t cmd_stm32_boot0(HandlerCtx &ctx, const ParsedCommand &cmd);
    static esp_err_t cmd_low_level(HandlerCtx &ctx, const ParsedCommand &cmd);
    static esp_err_t cmd_read_all(HandlerCtx &ctx, const ParsedCommand &cmd);
    static esp_err_t cmd_delays(HandlerCtx &ctx, const ParsedCommand &cmd);
    static esp_err_t cmd_ping(HandlerCtx &ctx, const ParsedCommand &cmd);
    static esp_err_t cmd_i2c_scan(HandlerCtx &ctx, const ParsedCommand &cmd);
    static esp_err_t cmd_oce_reset(HandlerCtx &ctx, const ParsedCommand &cmd);
    static esp_err_t cmd_bt_status(HandlerCtx &ctx, const ParsedCommand &cmd);
    static esp_err_t cmd_bt_forward(HandlerCtx &ctx, const ParsedCommand &cmd);

    QueueHandle_t event_queue_ = nullptr;
    volatile bool state_event_pending_ = false;
    int64_t last_state_event_ms_ = 0;

    CommandServices services_{};
    TaskHandle_t task_handle_ = nullptr;
    volatile bool stop_requested_ = false;
    mutable portMUX_TYPE stats_lock_ = portMUX_INITIALIZER_UNLOCKED;
    CommandStats stats_{};

    LineAssembler uart_lines_{};

    // Protocole structuré (v2) demandé par canal (indice = CommandChannel)
    bool proto_v2_[3] = {false, false, false};
    bool is_v2(CommandChannel ch) const {
        const auto i = static_cast<size_t>(ch);
        return i < 3 && proto_v2_[i];
    }
    /** PROTO:<n> : choisit le protocole du canal. */
    esp_err_t handle_proto_line(CommandChannel channel, const char *line);
    /** Ligne ACK finale d'une commande numérique (canaux en v2 seulement). */
    void send_ack(CommandChannel channel, long type, esp_err_t err, const char *code = nullptr);
    /** Oublie le mode v2 des canaux Bluetooth déconnectés. */
    void forget_disconnected_channels();
    bool uart_driver_ready_ = false;
};

}  // namespace dsproamp::protocol
