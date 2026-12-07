#pragma once

// Réglage demandé par l'écran (TFT ou LCD 16x2) ou les boutons de l'ampli. L'écran ne touche pas
// lui-même au DSP ni aux amplis : il dépose l'action dans la file de commandes et la tâche
// commandes l'exécute (un seul point d'écriture pour l'audio, notifications EVT:STATE cohérentes,
// pas d'écriture I2C bloquante dans la boucle d'affichage).

#include <cstdint>
#include "eq_types.hpp"

namespace dsproamp::protocol {

enum class UiActionKind : uint8_t {
    VolumeBalance = 0,  // a = volume (dB), b = balance (dB)
    EqBand,             // index = bande, band = réglage complet
    Source,             // index = entrée (0 Ana, 1 BT, 2 USB, 3 SPDIF)
    Delay,              // index = cellule (1..3, 4 = tout réappliquer), a = ms
    SampleRate,         // index = cadence (0..3)
    AnalogVolume,       // index = masque des voies (bit0 G, bit1 D), a = dB
    AmpGain,            // index = ampli, flag = 1 numérique / 0 analogique, a = gain (code)
    AmpPwm,             // a = multiplicateur PWM (code)
    AmpResetOce,        // réarmement surintensité
    CtrlSet,            // id = contrôle générique de la map, a = valeur
};

struct UiAction {
    UiActionKind kind = UiActionKind::VolumeBalance;
    uint8_t index = 0;
    uint8_t flag = 0;
    uint16_t id = 0;
    float a = 0.0f;
    float b = 0.0f;
    dsp::EqBandConfig band{};
};

}  // namespace dsproamp::protocol
