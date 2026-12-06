#pragma once

#include <cstdint>
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "driver/rmt_types.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "sdkconfig.h"

namespace dsproamp::input {

enum class ButtonEvent : uint8_t {
    None = 0,
    ShortPress,
    LongPress,
};

enum class ButtonId : uint8_t {
    Front = 0,
    Front1 = 1,
    Front2 = 2,
};

enum class InputEventType : uint8_t {
    None = 0,
    Encoder,
    Button,
    Ir,
};

enum class IrButton : uint8_t {
    None = 0,
    Up,
    Down,
    Left,
    Right,
    Menu,
    PlayPause,
    Ok,
};

struct IrEvent {
    IrButton button = IrButton::None;
    uint32_t raw_code = 0;
    bool is_repeat = false;
    uint16_t repeat_count = 0;  // trames de répétition reçues depuis l'appui (accélération)
    bool long_press = false;    // Menu maintenu (~0,8 s) ; Menu bref : envoyé au relâchement
};

struct InputEvent {
    InputEventType type = InputEventType::None;
    int64_t timestamp_ms = 0;
    int32_t encoder_raw_delta = 0;
    int32_t encoder_accel_delta = 0;
    int32_t encoder_raw_count = 0;
    uint32_t encoder_interval_ms = 0;
    ButtonId button_id = ButtonId::Front;
    ButtonEvent button_event = ButtonEvent::None;
    uint32_t button_held_ms = 0;
    IrEvent ir = {};
};

struct InputStats {
    uint32_t encoder_events = 0;
    uint32_t button_events = 0;
    uint32_t ir_events = 0;
    uint32_t dropped_events = 0;
};

/**
 * @brief Décodeur matériel d'encodeur rotatif en quadrature via ESP32 PCNT (Pulse Counter).
 *
 * Inclut un filtre glitch matériel (<= 12 us) et une période réfractaire logicielle
 * de 30 ms afin d'absorber les rebonds des broches input-only GPIO 36/39.
 */
class RotaryEncoder {
public:
    RotaryEncoder() = default;
    ~RotaryEncoder();

    RotaryEncoder(const RotaryEncoder &) = delete;
    RotaryEncoder &operator=(const RotaryEncoder &) = delete;

    esp_err_t init(gpio_num_t pin_a, gpio_num_t pin_b,
                   uint32_t glitch_ns = 10000, uint32_t blanking_ms = 30);
    esp_err_t deinit();

    bool is_initialized() const { return unit_ != nullptr; }
    int32_t get_raw_count() const;

    /**
     * @brief Lit un cran valide hors période réfractaire avec delta brut (±1) et accéléré.
     */
    bool poll_step(int32_t &raw_delta, int32_t &accel_delta, uint32_t *interval_ms = nullptr);

    /**
     * @brief Retourne -1, 0 ou +1 si un cran valide a été franchi hors période réfractaire.
     */
    int32_t poll_delta();

private:
    pcnt_unit_handle_t unit_ = nullptr;
    pcnt_channel_handle_t chan_ = nullptr;
    int32_t last_count_ = 0;
    int64_t last_step_ms_ = 0;
    uint32_t blanking_ms_ = 30;
    int32_t last_dir_ = 0;
    uint8_t fast_streak_ = 0;
};

/**
 * @brief Gestionnaire de bouton poussoir avec anti-rebond logiciel et appui court/long.
 */
class ButtonHandler {
public:
    esp_err_t init(gpio_num_t pin, bool active_high = false,
                   uint32_t debounce_ms = 50, uint32_t long_press_ms = 1000);
    ButtonEvent poll(uint32_t *held_ms_out = nullptr);
    bool is_pressed() const { return stable_pressed_; }

private:
    gpio_num_t pin_ = GPIO_NUM_NC;
    bool active_high_ = false;
    bool initialized_ = false;
    bool last_raw_pressed_ = false;
    bool stable_pressed_ = false;
    bool ignore_until_release_ = false;
    int64_t last_raw_change_ms_ = 0;
    int64_t press_start_ms_ = 0;
    uint32_t debounce_ms_ = 50;
    uint32_t long_press_ms_ = 1000;
};

/**
 * @brief Récepteur infrarouge matériel basé sur le contrôleur RMT RX (ESP-IDF v5).
 *        Décode les trames NEC 32-bit Apple Remote (KY-022 sur GPIO 17 en mode TFT).
 */
class IrRemoteRmt {
public:
    IrRemoteRmt() = default;
    ~IrRemoteRmt();

    IrRemoteRmt(const IrRemoteRmt &) = delete;
    IrRemoteRmt &operator=(const IrRemoteRmt &) = delete;

    esp_err_t init(gpio_num_t rx_gpio);
    esp_err_t deinit();

    bool is_initialized() const { return rx_chan_ != nullptr; }
    bool poll(IrEvent &out_event);

    static const char *button_name(IrButton button);

private:
    rmt_channel_handle_t rx_chan_ = nullptr;
    QueueHandle_t rx_queue_ = nullptr;
#if defined(CONFIG_DSPROAMP_HW_TFT_TOUCH)
    struct SymbolStorage;
    SymbolStorage *storage_ = nullptr;
    uint32_t last_valid_code_ = 0;
    IrButton last_valid_button_ = IrButton::None;
    int64_t last_button_ms_ = 0;
    int64_t last_rx_activity_ms_ = 0;
    uint16_t repeat_count_ = 0;
    bool menu_pending_ = false;  // Menu reçu : court ou long selon la suite des répétitions
#endif
};

/**
 * @brief Façade unifiée des entrées physiques + tâche FreeRTOS dédiée (Core 1, prio 10).
 */
class InputManager {
public:
    InputManager() = default;
    ~InputManager();

    InputManager(const InputManager &) = delete;
    InputManager &operator=(const InputManager &) = delete;

    esp_err_t init(QueueHandle_t event_queue);
    esp_err_t start_scanner_task(BaseType_t core_id = 1, UBaseType_t priority = 10);
    esp_err_t stop_scanner_task();
    esp_err_t deinit();

    bool is_initialized() const { return initialized_; }
    bool is_running() const { return task_handle_ != nullptr; }
    int32_t get_encoder_raw_count() const { return encoder_.get_raw_count(); }
    bool is_button_pressed(ButtonId id = ButtonId::Front) const;
    InputStats get_stats() const;

    static const char *button_id_name(ButtonId id);
    static const char *button_event_name(ButtonEvent ev);

private:
    static void scanner_task_entry(void *arg);
    void scanner_loop();
    void poll_button(ButtonHandler &btn, ButtonId id);
    void push_event(const InputEvent &ev);

    RotaryEncoder encoder_;
    ButtonHandler front_button_;
#if defined(CONFIG_DSPROAMP_HW_LCD_2X16)
    ButtonHandler front_button_1_;
    ButtonHandler front_button_2_;
#elif defined(CONFIG_DSPROAMP_HW_TFT_TOUCH)
    IrRemoteRmt ir_remote_;
#endif
    QueueHandle_t event_queue_ = nullptr;
    TaskHandle_t task_handle_ = nullptr;
    volatile bool stop_requested_ = false;
    bool initialized_ = false;
    InputStats stats_{};
};

}  // namespace dsproamp::input
