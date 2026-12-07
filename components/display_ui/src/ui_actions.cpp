#include "ui_actions.hpp"

#include <cstring>
#include "audio_manager.hpp"
#include "config_manager.hpp"
#include "dspmap_service.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "protocol_types.hpp"
#include "tas5760m.hpp"
#include "ui_action.hpp"

namespace dsproamp::ui {

namespace {

using protocol::UiAction;
using protocol::UiActionKind;

static_assert(sizeof(UiAction) <= sizeof(protocol::CommandMessage::payload),
              "UiAction doit tenir dans la charge utile d'un CommandMessage");

/** Exécution immédiate (pas de file : banc de rendu, ou tâche commandes pas encore lancée). */
void run_now(const UiServices &svc, const UiAction &a) {
    switch (a.kind) {
        case UiActionKind::VolumeBalance:
            if (svc.audio != nullptr) svc.audio->set_volume_balance(a.a, a.b);
            break;
        case UiActionKind::EqBand:
            if (svc.audio != nullptr) svc.audio->apply_eq_band(a.index, a.band);
            break;
        case UiActionKind::Source:
            if (svc.audio != nullptr) svc.audio->select_source(static_cast<audio::AudioSource>(a.index));
            break;
        case UiActionKind::Delay:
            if (svc.audio != nullptr) svc.audio->set_delay_ms(a.index, a.a);
            break;
        case UiActionKind::SampleRate:
            if (svc.audio != nullptr) svc.audio->select_sample_rate(static_cast<audio::SampleRate>(a.index), false);
            break;
        case UiActionKind::AnalogVolume:
            if (svc.audio != nullptr) svc.audio->set_analog_volume_db(a.index, a.a);
            break;
        case UiActionKind::AmpGain:
        case UiActionKind::AmpPwm:
            if (svc.amps != nullptr) {
                if (a.kind == UiActionKind::AmpGain) {
                    svc.amps->set_gain(static_cast<uint8_t>(a.a), a.flag != 0, static_cast<amp::AmpIndex>(a.index));
                } else {
                    svc.amps->set_pwm_mode(static_cast<uint8_t>(a.a));
                }
                if (svc.config != nullptr) {
                    uint8_t regs[2][amp::kRegCount] = {};
                    svc.amps->get_cached_registers(regs);
                    svc.config->update(cfg::SaveMask::AmpRegs,
                                       [&](cfg::AppConfig &c) { std::memcpy(c.amp_regs, regs, sizeof(regs)); });
                }
            }
            break;
        case UiActionKind::AmpResetOce:
            if (svc.amps != nullptr) svc.amps->reset_oce_error_all();
            break;
        case UiActionKind::CtrlSet:
            if (svc.dsp_map != nullptr) svc.dsp_map->ctrl_set(a.id, a.a);
            break;
    }
}

void post(const UiServices &svc, const UiAction &a) {
    if (svc.command_queue == nullptr) {
        run_now(svc, a);
        return;
    }
    protocol::CommandMessage msg{};
    msg.is_ui_action = true;
    std::memcpy(msg.payload, &a, sizeof(a));
    // La tâche commandes (priorité plus haute, même cœur) prend la main dès le dépôt : l'ordre des
    // réglages est conservé et l'écran continue de tourner pendant les écritures I2C.
    if (xQueueSend(svc.command_queue, &msg, pdMS_TO_TICKS(50)) != pdTRUE) {
        run_now(svc, a);  // file saturée : mieux vaut un réglage direct qu'un réglage perdu
    }
}

}  // namespace

void ui_set_volume_balance(const UiServices &svc, float vol_db, float bal_db) {
    UiAction a;
    a.kind = UiActionKind::VolumeBalance;
    a.a = vol_db;
    a.b = bal_db;
    post(svc, a);
}

void ui_apply_eq_band(const UiServices &svc, uint8_t band_index, const dsp::EqBandConfig &band) {
    UiAction a;
    a.kind = UiActionKind::EqBand;
    a.index = band_index;
    a.band = band;
    post(svc, a);
}

void ui_select_source(const UiServices &svc, uint8_t source) {
    UiAction a;
    a.kind = UiActionKind::Source;
    a.index = source;
    post(svc, a);
}

void ui_set_delay(const UiServices &svc, uint8_t cell, float ms) {
    UiAction a;
    a.kind = UiActionKind::Delay;
    a.index = cell;
    a.a = ms;
    post(svc, a);
}

void ui_select_sample_rate(const UiServices &svc, uint8_t rate) {
    UiAction a;
    a.kind = UiActionKind::SampleRate;
    a.index = rate;
    post(svc, a);
}

void ui_set_analog_volume(const UiServices &svc, uint8_t channel_mask, float gain_db) {
    UiAction a;
    a.kind = UiActionKind::AnalogVolume;
    a.index = channel_mask;
    a.a = gain_db;
    post(svc, a);
}

void ui_amp_set_gain(const UiServices &svc, uint8_t gain_code, bool digital, uint8_t amp_index) {
    UiAction a;
    a.kind = UiActionKind::AmpGain;
    a.index = amp_index;
    a.flag = digital ? 1 : 0;
    a.a = static_cast<float>(gain_code);
    post(svc, a);
}

void ui_amp_set_pwm(const UiServices &svc, uint8_t pwm_code) {
    UiAction a;
    a.kind = UiActionKind::AmpPwm;
    a.a = static_cast<float>(pwm_code);
    post(svc, a);
}

void ui_amp_reset_oce(const UiServices &svc) {
    UiAction a;
    a.kind = UiActionKind::AmpResetOce;
    post(svc, a);
}

void ui_ctrl_set(const UiServices &svc, uint16_t ctrl_id, float value) {
    UiAction a;
    a.kind = UiActionKind::CtrlSet;
    a.id = ctrl_id;
    a.a = value;
    post(svc, a);
}

}  // namespace dsproamp::ui
