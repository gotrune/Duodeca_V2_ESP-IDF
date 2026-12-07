#pragma once

// Réglages demandés par l'écran : déposés dans la file de commandes (exécutés par la tâche
// commandes), ou exécutés tout de suite s'il n'y a pas de file (banc de rendu, démarrage).

#include <cstdint>
#include "display_ui.hpp"
#include "eq_types.hpp"

namespace dsproamp::ui {

void ui_set_volume_balance(const UiServices &svc, float vol_db, float bal_db);
void ui_apply_eq_band(const UiServices &svc, uint8_t band_index, const dsp::EqBandConfig &band);
void ui_select_source(const UiServices &svc, uint8_t source);
void ui_set_delay(const UiServices &svc, uint8_t cell, float ms);
void ui_select_sample_rate(const UiServices &svc, uint8_t rate);
void ui_set_analog_volume(const UiServices &svc, uint8_t channel_mask, float gain_db);
/** Gain TAS5760M ; la tâche commandes mémorise ensuite les registres (NVS). */
void ui_amp_set_gain(const UiServices &svc, uint8_t gain_code, bool digital, uint8_t amp_index);
void ui_amp_set_pwm(const UiServices &svc, uint8_t pwm_code);
void ui_amp_reset_oce(const UiServices &svc);
void ui_ctrl_set(const UiServices &svc, uint16_t ctrl_id, float value);

}  // namespace dsproamp::ui
