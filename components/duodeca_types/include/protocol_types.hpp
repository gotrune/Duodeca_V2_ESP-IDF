#pragma once

// Types du protocole partagés par le répartiteur de commandes et les transports (Bluetooth),
// sans dépendance entre ces composants.

#include <cstdint>

namespace dsproamp::protocol {

enum class CommandChannel : uint8_t {
    Uart = 0,
    BleNus = 1,
    BtSpp = 2,
};

struct CommandMessage {
    CommandChannel source_channel = CommandChannel::Uart;
    /** Ligne reçue trop longue (ignorée) : le répartiteur répond une erreur, payload vide. */
    bool line_too_long = false;
    /** Réglage demandé par l'écran : payload = protocol::UiAction (ui_action.hpp), pas une ligne. */
    bool is_ui_action = false;
    char payload[124] = {};
};

static_assert(sizeof(CommandMessage) <= 128, "CommandMessage must fit in 128-byte queue slot");

}  // namespace dsproamp::protocol
