#pragma once

/**
 * @file ui_map_view.hpp
 * @brief Vue « écran » de la map DSP active : quelles bandes, quels délais, quelles sources
 *        afficher, et sous quels libellés (profil IHM de dspmap::DspMapService).
 *
 * Mise à jour par la tâche IHM (map_view_refresh à chaque trame) ; les pages TFT et LCD ne
 * proposent que ce que la map contient réellement.
 */

#include <cstdint>
#include "display_ui.hpp"

namespace dsproamp::ui {

inline constexpr int kGroupAll = -1;
inline constexpr int kGroupEq = 0;      // bandes utilisateur (rôles 1..12)
inline constexpr int kGroupFilter = 1;  // filtres de sortie (rôles 13..18)

struct UiMapView {
    uint32_t generation = 0;
    char map_name[32] = "";

    uint8_t band_count = 0;  // bandes EQ + filtres, ordre croissant des rôles
    uint8_t bands[18] = {};
    uint8_t band_group[18] = {};
    char band_labels[18][17] = {};

    uint8_t delay_count = 0;
    uint8_t delay_cells[3] = {};  // cellule firmware 1..3
    uint16_t delay_limits[3] = {};
    char delay_labels[3][17] = {};

    uint8_t vol_count = 0;        // volumes analogiques DSP présents (rôles 48/49)
    uint8_t vol_channels[2] = {};  // 0 = G (rôle 48), 1 = D (rôle 49)
    char vol_labels[2][17] = {};

    uint8_t source_count = 0;
    uint8_t source_phys[4] = {};  // AppConfig.src (0=Ana, 1=BT, 2=USB, 3=SPDIF)
    char source_labels[4][17] = {};
};

/** @brief Relit le profil IHM si la map a changé ; retourne true si la vue a changé. */
bool map_view_refresh(const UiServices &svc);
const UiMapView &map_view();

bool mv_has_band(uint8_t band, int group = kGroupAll);
uint8_t mv_band_count(int group = kGroupAll);
/** @brief Première bande du groupe (0 si aucune). */
uint8_t mv_first_band(int group = kGroupAll);
/** @brief Bande suivante / précédente du groupe (boucle) ; `cur` absent -> première bande. */
uint8_t mv_step_band(uint8_t cur, int dir, int group = kGroupAll);
const char *mv_band_label(uint8_t band);

const char *mv_delay_label(int slot);
uint8_t mv_delay_cell(int slot);
/** @brief Délai max (ms) du tampon réel du bloc à la fréquence `framerate` (0..3). */
float mv_delay_max_ms(int slot, uint8_t framerate);

const char *mv_vol_label(int slot);
/** @brief Voie (0 = G, 1 = D) du volume analogique n° `slot`, 0xFF si absent. */
uint8_t mv_vol_channel(int slot);

/** @brief Source suivante / précédente parmi celles de la map. */
uint8_t mv_step_source(uint8_t cur_phys, int dir);
const char *mv_source_label(uint8_t phys);
/** @brief Libellé court (4 caractères) pour le LCD 16x2. */
const char *mv_source_short(uint8_t phys, char (&buf)[5]);

}  // namespace dsproamp::ui
