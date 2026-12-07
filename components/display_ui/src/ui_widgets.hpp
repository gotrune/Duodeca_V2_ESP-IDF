#pragma once

/**
 * @file ui_widgets.hpp
 * @brief Composants de l'IHM « onglets en bas » (TFT) : barre d'onglets, icônes, sélecteur,
 *        cartes, lignes de réglage, courbes de réponse.
 */

#include <cstdint>
#include "ui_internal.hpp"

namespace dsproamp::ui {

// --- Barre d'onglets (y = 264..319, 6 onglets de 80 px) ------------------------------------
inline constexpr int16_t kTabBarY = 264;

enum class Tab : uint8_t { Home = 0, Eq, Filters, Comp, Outputs, System, Count };

/** @brief Page ouverte par un onglet, selon la map active (Main si l'onglet est sans objet). */
PageId tab_target(Tab tab, const UiServices &svc);
/** @brief Onglet auquel appartient une page (Système pour ses sous-pages). */
Tab tab_of_page(PageId page);
bool tab_available(Tab tab, const UiServices &svc);
/** @brief Dessine la barre ; `focus` (télécommande, page Accueil) entoure un onglet. */
void draw_tab_bar(St7796Spi &tft, const UiTheme &theme, PageId page, const UiServices &svc,
                  Tab focus = Tab::Count);
/** @brief true si le toucher est dans la barre (page demandée le cas échéant). */
bool tab_bar_touch(int16_t x, int16_t y, PageId page, UiState &s, const UiServices &svc);

// --- Petits composants ----------------------------------------------------------------------
inline constexpr Rect kRectSubBack{10, 8, 52, 38};

/** @brief Cadre orange de l'élément choisi à la télécommande (effacé si `on` est faux). */
void draw_focus_ring(St7796Spi &tft, const UiTheme &theme, const Rect &r, bool on, int16_t gap = 3);

void draw_flat_button(St7796Spi &tft, const UiTheme &theme, const Rect &r, const char *label,
                      uint16_t color);
/** @brief Titre de sous-page (Système) avec bouton retour. */
/** Bouton de pas +/- dessiné en contour (couleur d'accent secondaire). */
void draw_step_button(St7796Spi &tft, const UiTheme &theme, const Rect &r, const char *label);
void draw_sub_header(St7796Spi &tft, const UiTheme &theme, const char *title);
/** @brief Carte : petit libellé en haut, valeur centrée. */
void draw_param_card(St7796Spi &tft, const UiTheme &theme, const Rect &r, const char *label,
                     const char *value, bool selected);
/** @brief Sélecteur à 2..4 segments ; `enabled` = masque des segments actifs. */
void draw_segments(St7796Spi &tft, const UiTheme &theme, const Rect &r, const char *const *labels,
                   int count, int active, uint8_t enabled = 0xFF);
/** @brief Segment touché, -1 hors du sélecteur. */
int segments_hit(const Rect &r, int count, int16_t x, int16_t y);

// --- Ligne de réglage : libellé + valeur, [-] curseur [+] ------------------------------------
enum class RowHit : uint8_t { None = 0, Body, Value, Minus, Plus, Slider };

void draw_slider_row(St7796Spi &tft, const UiTheme &theme, const Rect &r, const char *label,
                     const char *value, float v, float lo, float hi, bool selected, bool full);
RowHit slider_row_hit(const Rect &r, int16_t x, int16_t y, float &out_norm);

// --- Courbes --------------------------------------------------------------------------------
enum class CurveMode : uint8_t {
    Eq = 0,   // bandes 1..12 de la map, ±12 dB, un point par bande
    Pair = 1, // passe-haut / passe-bas d'une voie, -36..+6 dB
};

/**
 * @brief Courbe de réponse. `full` redessine le cadre ; sinon seule l'ancienne courbe est effacée
 *        (pas de clignotement pendant un réglage). `band_a` = bande repérée ; en mode Pair,
 *        `band_a` / `band_b` = les deux filtres de la voie (0 = absent).
 */
void draw_response_curve(St7796Spi &tft, const UiTheme &theme, const Rect &r,
                         const cfg::AppConfig &cfg, CurveMode mode, uint8_t band_a, uint8_t band_b,
                         uint8_t marker_band, bool full);

/** @brief Courbe entrée / sortie d'un compresseur (seuil et ratio en dB). */
void draw_comp_curve(St7796Spi &tft, const UiTheme &theme, const Rect &r, float threshold_db,
                     float ratio, float min_db);

// --- Contrôles de la map : compresseurs et autres blocs ---------------------------------------
struct CompUnit {
    int8_t thr[2] = {-1, -1};   // index CTRL du seuil : voie G (ou unique), voie D
    int8_t gain[2] = {-1, -1};  // index CTRL du gain de sortie
    char name[17] = "";
};

inline constexpr int kMaxCompUnits = 8;

struct CtrlView {
    uint32_t generation = 0;
    bool built = false;
    uint8_t comp_count = 0;
    CompUnit comps[kMaxCompUnits]{};
    uint8_t other_count = 0;
    uint8_t others[64] = {};  // index CTRL hors compresseurs
};

/** @brief Classe les contrôles de la map active (relu seulement si la table a changé). */
const CtrlView &ctrl_view(const UiServices &svc);

// --- Pages Filtres et Compresseur (pages_dsp.cpp) ---------------------------------------------
void page_filters_begin(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc);
void page_filters_update(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc);
bool page_filters_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc);
void filters_adjust(UiState &s, const UiServices &svc, int dir);
void filters_toggle(UiState &s, const UiServices &svc);
/** @brief Élément suivant : voie, puis fréquence, type, Q, gain de chaque filtre. */
void filters_cycle(UiState &s, int dir);

void page_comp_begin(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc);
void page_comp_update(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc);
bool page_comp_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc);
void comp_adjust(UiState &s, const UiServices &svc, int steps);
/** @brief Voie suivante (G, D, G+D) puis compresseur suivant. */
void comp_next_side(UiState &s, const UiServices &svc);
/** @brief Élément suivant : sélecteur, seuil, gain, voie, compresseur. */
void comp_cycle(UiState &s, const UiServices &svc, int dir);

/** @brief Réglage d'un paramètre de bande (1 état, 2 fréq, 3 gain, 4 Q, 5 type). */
void band_param_adjust(const UiServices &svc, uint8_t band, int param, int dir, dsp::EqBandConfig cfg);
/** @brief Clavier numérique sur le contrôle n° `index` (et `index2` s'il est lié, sinon -1). */
void open_ctrl_keypad(UiState &s, const UiServices &svc, int index, int index2, PageId return_page);

// =============================================================================
// Table des pages (ui_pages/page_table.cpp)
// =============================================================================

/** Contexte commun des pages : ce dont les fonctions de dessin et de toucher ont besoin. */
struct PageCtx {
    St7796Spi &tft;
    const UiTheme &theme;
    UiState &s;
    const UiServices &svc;
    const UiDrivers &drv;
    int64_t now_ms;
    bool theme_changed = false;  // mis à vrai par une page qui change de thème (Écran)
};

/** Fonctions d'une page : premier dessin, mise à jour partielle, toucher. */
struct PageOps {
    PageId id;
    void (*begin)(PageCtx &ctx);
    void (*update)(PageCtx &ctx);
    void (*touch)(PageCtx &ctx, int16_t x, int16_t y);
};

/** Fonctions de la page `id` (page de démarrage si inconnue). */
const PageOps &page_ops(PageId id);
size_t page_table_size();

}  // namespace dsproamp::ui
