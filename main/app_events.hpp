#pragma once

#include <cstddef>
#include <cstdint>
#include "adau1701.hpp"
#include "audio_manager.hpp"
#include "bt_subsystem.hpp"
#include "command_protocol.hpp"
#include "config_manager.hpp"
#include "display_ui.hpp"
#include "dspmap_service.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "input_manager.hpp"
#include "si5351.hpp"
#include "tas5760m.hpp"

namespace dsproamp {

// Affectation des cœurs et priorités FreeRTOS (conforme architecture 04)
namespace task_cfg {
inline constexpr BaseType_t kCoreAudioBt = 0;
inline constexpr BaseType_t kCoreUiControl = 1;

inline constexpr UBaseType_t kPrioI2sAudio = 19;
inline constexpr UBaseType_t kPrioInputScanner = 10;
inline constexpr UBaseType_t kPrioCmdDispatcher = 8;
inline constexpr UBaseType_t kPrioUiRender = 5;
inline constexpr UBaseType_t kPrioUsbRateMon = 3;
inline constexpr UBaseType_t kPrioNvsSaver = 2;

inline constexpr size_t kCommandQueueLength = 16;
inline constexpr size_t kCommandSlotBytes = sizeof(protocol::CommandMessage);
inline constexpr size_t kInputQueueLength = 32;
inline constexpr size_t kInputSlotBytes = sizeof(input::InputEvent);
}  // namespace task_cfg

/**
 * @brief Contexte applicatif central regroupant les pilotes et primitives inter-tâches.
 */
struct AppContext {
    dsp::Adau1701Dsp dsp;
    dspmap::DspMapService dsp_map;
    amp::Tas5760mAmp amps;
    clock::Si5351Clock clock;
    audio::AudioManager audio;
    bt::BtSubsystem bt;
    ui::DisplayUi display;
    cfg::ConfigManager config;
    protocol::CommandDispatcher cmd_dispatcher;
    input::InputManager inputs;

    QueueHandle_t command_queue = nullptr;
    QueueHandle_t input_queue = nullptr;
    SemaphoreHandle_t app_state_mutex = nullptr;
};

}  // namespace dsproamp
