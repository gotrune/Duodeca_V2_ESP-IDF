#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include "amp_types.hpp"
#include "eq_types.hpp"

namespace dsproamp::cfg {

inline constexpr const char *kNvsNamespace = "dsproamp";

// Clés NVS typées (remplacement du stockage SPIFFS d'origine)
namespace nvs_keys {
inline constexpr const char *kVolume = "vol";
inline constexpr const char *kBalance = "bal";
inline constexpr const char *kSource = "src";
inline constexpr const char *kFramerate = "fs";
inline constexpr const char *kDelays = "delays";
inline constexpr const char *kEqBands = "eq_bands";
inline constexpr const char *kAmpRegs = "amp_regs";
inline constexpr const char *kBtName = "bt_name";
inline constexpr const char *kLcdCfg = "lcd_cfg";
inline constexpr const char *kTouchCal = "touch_cal";
inline constexpr const char *kSchemaVersion = "cfg_ver";
inline constexpr const char *kAnalogVol = "avol";   // blob float[2] : volume analogique DSP G/D (rôles 48/49)
// Réglages par map DSP (EQ, délais, source) : les clés globales ci-dessus contiennent ceux de
// la map active ; ceux des autres maps sont rangés sous "mp_<profile_id hex>" (MapSettingsBlob).
inline constexpr const char *kMapActive = "mp_active";   // u32 : profile_id de la map active
inline constexpr const char *kMapActiveCrc = "mp_crc";   // u32 : defaults_crc de la map active
inline constexpr const char *kMapLru = "mp_lru";         // blob u32[kMaxMapProfiles] (récent d'abord)
}  // namespace nvs_keys

/** @brief Nombre de maps dont les réglages sont mémorisés (NVS 20 Ko : ~560 o par map). */
inline constexpr size_t kMaxMapProfiles = 6;

inline constexpr uint8_t kCurrentSchemaVersion = 1;

struct LcdConfig {
    uint8_t brightness = 120;
    uint16_t timeout_ms = 10000;
    uint8_t theme_id = 0;
};

struct TouchCalibration {
    uint16_t cal_data[5] = {};
};

inline constexpr float kAnalogVolMinDb = -80.0f;
inline constexpr float kAnalogVolMaxDb = 24.0f;

struct AppConfig {
    dsp::EqBandConfig eq_bands[dsp::kNumEqBands]{};
    float volume_general_db = -20.0f;
    float balance_db = 0.0f;
    uint8_t src = 1;        // 0=Analogique, 1=Bluetooth, 2=USB, 3=SPDIF
    uint8_t framerate = 1;  // 0=44.1k, 1=48k, 2=88.2k, 3=96k
    float delays_ms[3] = {1.0f, 1.0f, 1.0f};
    /**
     * Volume analogique DSP G/D (dB, rôles VOL_ANALOG_L/R). NaN = jamais réglé par
     * l'utilisateur : la valeur compilée dans la map active est conservée.
     */
    float analog_vol_db[2] = {std::numeric_limits<float>::quiet_NaN(),
                              std::numeric_limits<float>::quiet_NaN()};
    uint8_t amp_regs[2][amp::kRegCount]{};
    char bt_name[52] = {};
    LcdConfig lcd{};
    TouchCalibration touch_cal{};
};

/** @brief Réglages d'une map DSP inactive, rangés en NVS sous "mp_<profile_id>". */
struct MapSettingsBlob {
    uint32_t version = 1;
    uint32_t defaults_crc = 0;
    dsp::EqBandConfig eq_bands[dsp::kNumEqBands]{};
    float delays_ms[3] = {1.0f, 1.0f, 1.0f};
    uint8_t src = 1;
    uint8_t reserved[3] = {};
};

enum class SaveMask : uint32_t {
    None = 0,
    Eq = 1U << 0,
    Volume = 1U << 1,
    Balance = 1U << 2,
    Source = 1U << 3,
    Framerate = 1U << 4,
    Delay = 1U << 5,
    AmpRegs = 1U << 6,
    BtName = 1U << 7,
    LcdCfg = 1U << 8,
    TouchCal = 1U << 9,
    AnalogVol = 1U << 10,
    All = 0x07FFU,
};

inline SaveMask operator|(SaveMask a, SaveMask b) {
    return static_cast<SaveMask>(static_cast<uint32_t>(a) | static_cast<uint32_t>(b));
}

}  // namespace dsproamp::cfg
