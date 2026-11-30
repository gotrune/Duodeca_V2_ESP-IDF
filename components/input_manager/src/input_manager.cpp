#include "input_manager.hpp"

#include "board_pins.hpp"
#include "esp_log.h"
#include "esp_timer.h"
#include "sdkconfig.h"

namespace dsproamp::input {

namespace {
constexpr const char *kTag = "input_manager";
constexpr uint32_t kScannerPeriodMs = 10;
constexpr uint32_t kScannerStackBytes = 3072;
}  // namespace

InputManager::~InputManager() {
    deinit();
}

esp_err_t InputManager::init(QueueHandle_t event_queue) {
    if (event_queue == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    if (initialized_) {
        return ESP_OK;
    }

    event_queue_ = event_queue;
    stats_ = {};
    stop_requested_ = false;

    esp_err_t err = encoder_.init(pins::kEncoderA, pins::kEncoderB, 10000, 30);
    if (err != ESP_OK) {
        deinit();
        return err;
    }

#if defined(CONFIG_DSPROAMP_HW_TFT_TOUCH)
    err = front_button_.init(pins::kFrontButton, false, 50, pins::kFrontButtonLongPressMs);
    if (err != ESP_OK) {
        deinit();
        return err;
    }
    err = ir_remote_.init(pins::kIrRecv);
    if (err != ESP_OK) {
        deinit();
        return err;
    }
#elif defined(CONFIG_DSPROAMP_HW_LCD_2X16)
    err = front_button_.init(pins::kFrontButton, false, 50, pins::kFrontButtonLongPressMs);
    if (err != ESP_OK) {
        deinit();
        return err;
    }
    err = front_button_1_.init(pins::kFrontButton1, false, 50, pins::kFrontButtonLongPressMs);
    if (err != ESP_OK) {
        deinit();
        return err;
    }
    err = front_button_2_.init(pins::kFrontButton2, false, 50, pins::kFrontButtonLongPressMs);
    if (err != ESP_OK) {
        deinit();
        return err;
    }
#endif

    initialized_ = true;
    ESP_LOGI(kTag, "InputManager initialise");
    return ESP_OK;
}

esp_err_t InputManager::start_scanner_task(BaseType_t core_id, UBaseType_t priority) {
    if (!initialized_) {
        return ESP_ERR_INVALID_STATE;
    }
    if (task_handle_ != nullptr) {
        return ESP_OK;
    }

    stop_requested_ = false;
    const BaseType_t ok = xTaskCreatePinnedToCore(
        scanner_task_entry,
        "input_scanner",
        kScannerStackBytes,
        this,
        priority,
        &task_handle_,
        core_id);
    if (ok != pdPASS) {
        task_handle_ = nullptr;
        ESP_LOGE(kTag, "Echec creation tache input_scanner");
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(kTag, "Tache input_scanner demarree (Core %d, prio %u, periode %lu ms)",
             static_cast<int>(core_id),
             static_cast<unsigned>(priority),
             static_cast<unsigned long>(kScannerPeriodMs));
    return ESP_OK;
}

esp_err_t InputManager::stop_scanner_task() {
    if (task_handle_ == nullptr) {
        return ESP_OK;
    }

    stop_requested_ = true;
    for (int i = 0; i < 20 && task_handle_ != nullptr; ++i) {
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    if (task_handle_ != nullptr) {
        vTaskDelete(task_handle_);
        task_handle_ = nullptr;
    }
    return ESP_OK;
}

esp_err_t InputManager::deinit() {
    stop_scanner_task();
    encoder_.deinit();
#if defined(CONFIG_DSPROAMP_HW_TFT_TOUCH)
    ir_remote_.deinit();
#endif
    event_queue_ = nullptr;
    initialized_ = false;
    return ESP_OK;
}

bool InputManager::is_button_pressed(ButtonId id) const {
    switch (id) {
        case ButtonId::Front:
            return front_button_.is_pressed();
#if defined(CONFIG_DSPROAMP_HW_LCD_2X16)
        case ButtonId::Front1:
            return front_button_1_.is_pressed();
        case ButtonId::Front2:
            return front_button_2_.is_pressed();
#endif
        default:
            return false;
    }
}

InputStats InputManager::get_stats() const {
    return stats_;
}

const char *InputManager::button_id_name(ButtonId id) {
    switch (id) {
        case ButtonId::Front:
            return "Front";
        case ButtonId::Front1:
            return "Front1";
        case ButtonId::Front2:
            return "Front2";
        default:
            return "Inconnu";
    }
}

const char *InputManager::button_event_name(ButtonEvent ev) {
    switch (ev) {
        case ButtonEvent::ShortPress:
            return "Appui court";
        case ButtonEvent::LongPress:
            return "Appui long";
        case ButtonEvent::None:
        default:
            return "Aucun";
    }
}

void InputManager::scanner_task_entry(void *arg) {
    auto *self = static_cast<InputManager *>(arg);
    if (self != nullptr) {
        self->scanner_loop();
    }
    vTaskDelete(nullptr);
}

void InputManager::scanner_loop() {
    while (!stop_requested_) {
        int32_t raw_delta = 0;
        int32_t accel_delta = 0;
        uint32_t interval_ms = 0;
        if (encoder_.poll_step(raw_delta, accel_delta, &interval_ms)) {
            InputEvent ev{};
            ev.type = InputEventType::Encoder;
            ev.timestamp_ms = esp_timer_get_time() / 1000;
            ev.encoder_raw_delta = raw_delta;
            ev.encoder_accel_delta = accel_delta;
            ev.encoder_raw_count = encoder_.get_raw_count();
            ev.encoder_interval_ms = interval_ms;
            push_event(ev);
        }

        poll_button(front_button_, ButtonId::Front);
#if defined(CONFIG_DSPROAMP_HW_LCD_2X16)
        poll_button(front_button_1_, ButtonId::Front1);
        poll_button(front_button_2_, ButtonId::Front2);
#elif defined(CONFIG_DSPROAMP_HW_TFT_TOUCH)
        IrEvent ir_ev{};
        while (ir_remote_.poll(ir_ev)) {
            InputEvent ev{};
            ev.type = InputEventType::Ir;
            ev.timestamp_ms = esp_timer_get_time() / 1000;
            ev.ir = ir_ev;
            push_event(ev);
        }
#endif

        vTaskDelay(pdMS_TO_TICKS(kScannerPeriodMs));
    }

    task_handle_ = nullptr;
}

void InputManager::poll_button(ButtonHandler &btn, ButtonId id) {
    uint32_t held_ms = 0;
    const ButtonEvent bev = btn.poll(&held_ms);
    if (bev == ButtonEvent::None) {
        return;
    }

    InputEvent ev{};
    ev.type = InputEventType::Button;
    ev.timestamp_ms = esp_timer_get_time() / 1000;
    ev.button_id = id;
    ev.button_event = bev;
    ev.button_held_ms = held_ms;
    push_event(ev);
}

void InputManager::push_event(const InputEvent &ev) {
    if (event_queue_ == nullptr) {
        ++stats_.dropped_events;
        return;
    }
    if (xQueueSend(event_queue_, &ev, 0) != pdTRUE) {
        ++stats_.dropped_events;
        ESP_LOGW(kTag, "File input_queue pleine, evenement ignore");
        return;
    }

    switch (ev.type) {
        case InputEventType::Encoder:
            ++stats_.encoder_events;
            break;
        case InputEventType::Button:
            ++stats_.button_events;
            break;
        case InputEventType::Ir:
            ++stats_.ir_events;
            break;
        case InputEventType::None:
        default:
            break;
    }
}

}  // namespace dsproamp::input
