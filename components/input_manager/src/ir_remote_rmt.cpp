#include "input_manager.hpp"

#include "esp_log.h"

#if defined(CONFIG_DSPROAMP_HW_TFT_TOUCH)
#include "driver/rmt_rx.h"
#include "esp_attr.h"
#include "esp_timer.h"
#endif

namespace dsproamp::input {

namespace {
constexpr const char *kTag = "ir_remote_rmt";
}  // namespace

const char *IrRemoteRmt::button_name(IrButton button) {
    switch (button) {
        case IrButton::Up:
            return "Fleche Haut";
        case IrButton::Down:
            return "Fleche Bas";
        case IrButton::Left:
            return "Fleche Gauche";
        case IrButton::Right:
            return "Fleche Droite";
        case IrButton::Menu:
            return "Menu";
        case IrButton::PlayPause:
            return "Play/Pause";
        case IrButton::Ok:
            return "OK";
        case IrButton::None:
        default:
            return "Aucun";
    }
}

#if defined(CONFIG_DSPROAMP_HW_TFT_TOUCH)

struct IrRemoteRmt::SymbolStorage {
    static constexpr size_t kMaxSymbols = 64;
    rmt_symbol_word_t symbols[kMaxSymbols];
    rmt_receive_config_t rcv_cfg;
};

namespace {
constexpr uint32_t kIrCodeUp = 0x77E15040U;
constexpr uint32_t kIrCodeDown = 0x77E13040U;
constexpr uint32_t kIrCodeLeft = 0x77E19040U;
constexpr uint32_t kIrCodeRight = 0x77E16040U;
constexpr uint32_t kIrCodeMenu = 0x77E1C040U;
constexpr uint32_t kIrCodePlayPause = 0x77E1FA40U;
constexpr uint32_t kIrCodeOk = 0x77E13A40U;
constexpr uint32_t kIrCodeShared = 0x77E1A040U;

bool in_range(uint16_t val, uint16_t min_us, uint16_t max_us) {
    return val >= min_us && val <= max_us;
}

IrButton lookup_apple_nec_button(uint32_t code) {
    switch (code) {
        case kIrCodeUp:
            return IrButton::Up;
        case kIrCodeDown:
            return IrButton::Down;
        case kIrCodeLeft:
            return IrButton::Left;
        case kIrCodeRight:
            return IrButton::Right;
        case kIrCodeMenu:
            return IrButton::Menu;
        case kIrCodePlayPause:
        case kIrCodeShared:
            return IrButton::PlayPause;
        case kIrCodeOk:
            return IrButton::Ok;
        default:
            return IrButton::None;
    }
}

enum class NecParseResult {
    Invalid = 0,
    Frame,
    Repeat,
};

NecParseResult parse_nec_msb_first(const rmt_symbol_word_t *syms, size_t num_syms,
                                   uint32_t *out_code) {
    if (syms == nullptr || num_syms < 1) {
        return NecParseResult::Invalid;
    }

    const rmt_symbol_word_t &leader = syms[0];
    if (!in_range(leader.duration0, 7500, 10500)) {
        return NecParseResult::Invalid;
    }

    // Trame de répétition NEC (~9000 us + ~2250 us)
    if (num_syms <= 4 && in_range(leader.duration1, 1700, 2800)) {
        return NecParseResult::Repeat;
    }

    // Trame NEC standard 32 bits (1 leader + 32 bits + stop)
    if (num_syms < 33 || !in_range(leader.duration1, 3500, 5500)) {
        return NecParseResult::Invalid;
    }

    uint32_t code = 0;
    for (size_t i = 1; i <= 32; ++i) {
        const uint16_t mark = syms[i].duration0;
        const uint16_t space = syms[i].duration1;
        if (!in_range(mark, 300, 850)) {
            return NecParseResult::Invalid;
        }
        code <<= 1;
        if (in_range(space, 1200, 2200)) {
            code |= 1U;
        } else if (!in_range(space, 300, 850)) {
            return NecParseResult::Invalid;
        }
    }

    *out_code = code;
    return NecParseResult::Frame;
}

IRAM_ATTR bool on_rmt_rx_done(rmt_channel_handle_t channel,
                              const rmt_rx_done_event_data_t *edata,
                              void *user_data) {
    (void)channel;
    QueueHandle_t queue = static_cast<QueueHandle_t>(user_data);
    BaseType_t high_task_wakeup = pdFALSE;
    if (queue != nullptr && edata != nullptr) {
        xQueueSendFromISR(queue, edata, &high_task_wakeup);
    }
    return high_task_wakeup == pdTRUE;
}
}  // namespace

IrRemoteRmt::~IrRemoteRmt() {
    deinit();
}

esp_err_t IrRemoteRmt::init(gpio_num_t rx_gpio) {
    if (rx_chan_ != nullptr) {
        return ESP_OK;
    }

    storage_ = new SymbolStorage();
    if (storage_ == nullptr) {
        return ESP_ERR_NO_MEM;
    }
    storage_->rcv_cfg.signal_range_min_ns = 1250;
    storage_->rcv_cfg.signal_range_max_ns = 12000000;

    rx_queue_ = xQueueCreate(4, sizeof(rmt_rx_done_event_data_t));
    if (rx_queue_ == nullptr) {
        deinit();
        return ESP_ERR_NO_MEM;
    }

    rmt_rx_channel_config_t rx_cfg = {};
    rx_cfg.gpio_num = rx_gpio;
    rx_cfg.clk_src = RMT_CLK_SRC_DEFAULT;
    rx_cfg.resolution_hz = 1000000;  // 1 us par tick
    rx_cfg.mem_block_symbols = SymbolStorage::kMaxSymbols;

    esp_err_t err = rmt_new_rx_channel(&rx_cfg, &rx_chan_);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "Echec creation canal RMT RX GPIO %d: %s",
                 static_cast<int>(rx_gpio), esp_err_to_name(err));
        deinit();
        return err;
    }

    rmt_rx_event_callbacks_t cbs = {};
    cbs.on_recv_done = on_rmt_rx_done;
    err = rmt_rx_register_event_callbacks(rx_chan_, &cbs, rx_queue_);
    if (err != ESP_OK) {
        deinit();
        return err;
    }

    err = rmt_enable(rx_chan_);
    if (err != ESP_OK) {
        deinit();
        return err;
    }

    err = rmt_receive(rx_chan_, storage_->symbols, sizeof(storage_->symbols),
                      &storage_->rcv_cfg);
    if (err != ESP_OK) {
        deinit();
        return err;
    }

    last_valid_code_ = 0;
    last_valid_button_ = IrButton::None;
    last_button_ms_ = 0;
    last_rx_activity_ms_ = 0;
    repeat_count_ = 0;

    ESP_LOGI(kTag, "Recepteur IR RMT initialise sur GPIO %d (1 MHz, NEC 32-bit)",
             static_cast<int>(rx_gpio));
    return ESP_OK;
}

esp_err_t IrRemoteRmt::deinit() {
    if (rx_chan_ != nullptr) {
        rmt_disable(rx_chan_);
        rmt_del_channel(rx_chan_);
        rx_chan_ = nullptr;
    }
    if (rx_queue_ != nullptr) {
        vQueueDelete(rx_queue_);
        rx_queue_ = nullptr;
    }
    delete storage_;
    storage_ = nullptr;
    last_valid_code_ = 0;
    last_valid_button_ = IrButton::None;
    last_button_ms_ = 0;
    last_rx_activity_ms_ = 0;
    repeat_count_ = 0;
    return ESP_OK;
}

bool IrRemoteRmt::poll(IrEvent &out_event) {
    if (rx_chan_ == nullptr || rx_queue_ == nullptr || storage_ == nullptr) {
        return false;
    }

    // Menu : appui bref décidé quand les répétitions s'arrêtent, appui long après ~0,8 s
    constexpr int64_t kMenuReleaseMs = 200;
    constexpr uint16_t kMenuLongRepeats = 7;
    if (menu_pending_ && (esp_timer_get_time() / 1000 - last_rx_activity_ms_) > kMenuReleaseMs) {
        menu_pending_ = false;
        out_event = IrEvent{};
        out_event.button = IrButton::Menu;
        out_event.raw_code = last_valid_code_;
        return true;
    }

    rmt_rx_done_event_data_t evt = {};
    if (xQueueReceive(rx_queue_, &evt, 0) != pdTRUE) {
        return false;
    }

    uint32_t raw_code = 0;
    const NecParseResult res = parse_nec_msb_first(evt.received_symbols, evt.num_symbols,
                                                   &raw_code);
    // Réarmer immédiatement la réception RMT pour la trame suivante
    const esp_err_t rx_err = rmt_receive(rx_chan_, storage_->symbols,
                                         sizeof(storage_->symbols), &storage_->rcv_cfg);
    if (rx_err != ESP_OK) {
        ESP_LOGW(kTag, "Echec rearmement RMT RX: %s", esp_err_to_name(rx_err));
    }

    const int64_t now_ms = esp_timer_get_time() / 1000;

    if (res == NecParseResult::Repeat) {
        if (last_valid_code_ != 0 && (now_ms - last_rx_activity_ms_) <= 600) {
            last_rx_activity_ms_ = now_ms;
            if (repeat_count_ < 0xFFFF) {
                ++repeat_count_;
            }
            if (last_valid_button_ == IrButton::Menu) {
                if (menu_pending_ && repeat_count_ >= kMenuLongRepeats) {
                    menu_pending_ = false;
                    out_event = IrEvent{};
                    out_event.button = IrButton::Menu;
                    out_event.raw_code = last_valid_code_;
                    out_event.long_press = true;
                    return true;
                }
            } else if (last_valid_button_ == IrButton::Up || last_valid_button_ == IrButton::Down ||
                       last_valid_button_ == IrButton::Left || last_valid_button_ == IrButton::Right) {
                if (repeat_count_ >= 4) {  // ~0,5 s avant la répétition
                    out_event = IrEvent{};
                    out_event.button = last_valid_button_;
                    out_event.raw_code = last_valid_code_;
                    out_event.is_repeat = true;
                    out_event.repeat_count = repeat_count_;
                    return true;
                }
            }
        } else {
            repeat_count_ = 0;
        }
        return false;
    }

    if (res != NecParseResult::Frame) {
        return false;
    }

    // Désambiguïsation du code partagé 0x77E1A040 (Play/Pause ou OK selon code précédent)
    uint32_t effective_code = raw_code;
    if (raw_code == kIrCodeShared) {
        if (last_valid_code_ == kIrCodePlayPause) {
            effective_code = kIrCodePlayPause;
        } else if (last_valid_code_ == kIrCodeOk) {
            effective_code = kIrCodeOk;
        }
    }

    const IrButton btn = lookup_apple_nec_button(effective_code);
    if (btn == IrButton::None) {
        ESP_LOGD(kTag, "Code IR NEC non mappe: 0x%08lX", static_cast<unsigned long>(raw_code));
        return false;
    }

    if ((now_ms - last_button_ms_) < 250) {
        return false;
    }

    last_button_ms_ = now_ms;
    last_rx_activity_ms_ = now_ms;
    last_valid_code_ = effective_code;
    last_valid_button_ = btn;
    repeat_count_ = 0;
    menu_pending_ = (btn == IrButton::Menu);
    if (menu_pending_) {
        return false;  // décidé plus tard (bref / long)
    }

    out_event = IrEvent{};
    out_event.button = btn;
    out_event.raw_code = raw_code;
    out_event.is_repeat = false;
    return true;
}

#else  // CONFIG_DSPROAMP_HW_LCD_2X16

IrRemoteRmt::~IrRemoteRmt() = default;

esp_err_t IrRemoteRmt::init(gpio_num_t rx_gpio) {
    (void)rx_gpio;
    return ESP_OK;
}

esp_err_t IrRemoteRmt::deinit() {
    return ESP_OK;
}

bool IrRemoteRmt::poll(IrEvent &out_event) {
    (void)out_event;
    return false;
}

#endif

}  // namespace dsproamp::input
