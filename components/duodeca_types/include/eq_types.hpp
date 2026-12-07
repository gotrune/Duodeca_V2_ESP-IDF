#pragma once

// Types de l'égaliseur partagés (configuration NVS, écran, protocole) sans dépendre du pilote ADAU1701.

#include <cstdint>

namespace dsproamp::dsp {

inline constexpr uint8_t kNumEqBands = 19;
inline constexpr uint8_t kNumUserEqBands = 12;

enum class FilterType : uint8_t {
    Peaking = 0,
    Parametric = 1,
    LowShelf = 2,
    HighShelf = 3,
    Lowpass = 4,
    Highpass = 5,
    Bandpass = 6,
    Bandstop = 7,
    ButterworthLowpass = 8,
    ButterworthHighpass = 9,
    BesselLowpass = 10,
    BesselHighpass = 11,
};

enum class EqPhase : uint8_t {
    Deg0 = 0,
    Deg180 = 1,
};

enum class EqState : uint8_t {
    Off = 0,
    On = 1,
};

struct EqBandConfig {
    float Q = 1.41f;
    float S = 0.0f;
    float bandwidth = 0.0f;
    float boost = 0.0f;
    float freq = 1000.0f;
    float gain = 0.0f;
    FilterType filter_type = FilterType::Peaking;
    EqPhase phase = EqPhase::Deg0;
    EqState state = EqState::On;
};

}  // namespace dsproamp::dsp
