#include "ui_widgets.hpp"

/**
 * @file page_table.cpp
 * @brief Table des pages de l'écran TFT : pour chaque PageId, les fonctions de premier dessin,
 *        de mise à jour (rendu partiel) et de toucher. DisplayUi ne fait plus qu'une recherche
 *        dans cette table ; ajouter une page = écrire ses fonctions et une ligne ici.
 */

namespace dsproamp::ui {

namespace {
using C = PageCtx;

void no_touch(C &, int16_t, int16_t) {}

const PageOps kPageTable[] = {
    {PageId::Initialization,
     [](C &c) { page_init_begin(c.tft, c.theme, c.s); },
     [](C &c) { page_init_update(c.tft, c.theme, c.s); },
     &no_touch},
    {PageId::Main,
     [](C &c) { page_main_begin(c.tft, c.theme, c.s, c.svc); },
     [](C &c) { page_main_update(c.tft, c.theme, c.s, c.svc); },
     [](C &c, int16_t x, int16_t y) { page_main_touch(x, y, c.s, c.svc); }},
    {PageId::Eq,
     [](C &c) { page_eq_begin(c.tft, c.theme, c.s, c.svc); },
     [](C &c) { page_eq_update(c.tft, c.theme, c.s, c.svc); },
     [](C &c, int16_t x, int16_t y) { page_eq_touch(x, y, c.s, c.svc); }},
    {PageId::Filters,
     [](C &c) { page_filters_begin(c.tft, c.theme, c.s, c.svc); },
     [](C &c) { page_filters_update(c.tft, c.theme, c.s, c.svc); },
     [](C &c, int16_t x, int16_t y) { page_filters_touch(x, y, c.s, c.svc); }},
    {PageId::Comp,
     [](C &c) { page_comp_begin(c.tft, c.theme, c.s, c.svc); },
     [](C &c) { page_comp_update(c.tft, c.theme, c.s, c.svc); },
     [](C &c, int16_t x, int16_t y) { page_comp_touch(x, y, c.s, c.svc); }},
    {PageId::Modules,
     [](C &c) { page_modules_begin(c.tft, c.theme, c.s, c.svc); },
     [](C &c) { page_modules_update(c.tft, c.theme, c.s, c.svc); },
     [](C &c, int16_t x, int16_t y) { page_modules_touch(x, y, c.s, c.svc); }},
    {PageId::Delay,
     [](C &c) { page_delay_begin(c.tft, c.theme, c.s, c.svc); },
     [](C &c) { page_delay_update(c.tft, c.theme, c.s, c.svc); },
     [](C &c, int16_t x, int16_t y) { page_delay_touch(x, y, c.s, c.svc); }},
    {PageId::AnalogVolume,
     [](C &c) { page_avol_begin(c.tft, c.theme, c.s, c.svc); },
     [](C &c) { page_avol_update(c.tft, c.theme, c.s, c.svc); },
     [](C &c, int16_t x, int16_t y) { page_avol_touch(x, y, c.s, c.svc); }},
    {PageId::Config,
     [](C &c) { page_config_begin(c.tft, c.theme, c.s, c.svc); },
     [](C &c) { page_config_update(c.tft, c.theme, c.s, c.svc); },
     [](C &c, int16_t x, int16_t y) { page_config_touch(x, y, c.s, c.svc, c.now_ms); }},
    {PageId::Amp,
     [](C &c) { page_amp_begin(c.tft, c.theme, c.s, c.svc); },
     [](C &c) { page_amp_update(c.tft, c.theme, c.s, c.svc, c.now_ms); },
     [](C &c, int16_t x, int16_t y) { page_amp_touch(x, y, c.s, c.svc); }},
    {PageId::Registers,
     [](C &c) { page_registers_begin(c.tft, c.theme, c.s, c.svc); },
     [](C &c) { page_registers_update(c.tft, c.theme, c.s, c.svc, c.now_ms); },
     [](C &c, int16_t x, int16_t y) { page_registers_touch(x, y, c.s, c.svc); }},
    {PageId::LcdConfig,
     [](C &c) { page_lcdcfg_begin(c.tft, c.theme, c.s, c.svc, c.now_ms); },
     [](C &c) { page_lcdcfg_update(c.tft, c.theme, c.s, c.svc); },
     [](C &c, int16_t x, int16_t y) { page_lcdcfg_touch(x, y, c.s, c.svc, c.theme_changed); }},
    {PageId::BluetoothInfo,
     [](C &c) { page_btinfo_begin(c.tft, c.theme, c.s, c.svc, c.now_ms); },
     [](C &c) { page_btinfo_update(c.tft, c.theme, c.s, c.svc, c.now_ms); },
     [](C &c, int16_t x, int16_t y) { page_btinfo_touch(x, y, c.s, c.svc); }},
    {PageId::General,
     [](C &c) { page_general_begin(c.tft, c.theme, c.s, c.svc); },
     [](C &c) { page_general_update(c.tft, c.theme, c.s); },
     [](C &c, int16_t x, int16_t y) { page_general_touch(x, y, c.s, c.svc); }},
    {PageId::Calib,
     [](C &c) { page_calib_begin(c.tft, c.theme, c.s, c.drv); },
     [](C &c) { page_calib_update(c.tft, c.theme, c.s, c.drv, c.svc, c.now_ms); },
     [](C &c, int16_t x, int16_t y) { page_calib_touch(x, y, c.tft, c.theme, c.s, c.now_ms); }},
    {PageId::NumericKeypad,
     [](C &c) { page_keypad_begin(c.tft, c.theme, c.s); },
     [](C &c) { page_keypad_update(c.tft, c.theme, c.s); },
     [](C &c, int16_t x, int16_t y) { page_keypad_touch(x, y, c.s, c.svc); }},
    {PageId::AzertyKeyboard,
     [](C &c) { page_azerty_begin(c.tft, c.theme, c.s); },
     [](C &c) { page_azerty_update(c.tft, c.theme, c.s); },
     [](C &c, int16_t x, int16_t y) { page_azerty_touch(x, y, c.s, c.svc); }},
};
}  // namespace

const PageOps &page_ops(PageId id) {
    for (const PageOps &p : kPageTable) {
        if (p.id == id) {
            return p;
        }
    }
    return kPageTable[0];  // page inconnue : écran de démarrage
}

size_t page_table_size() {
    return sizeof(kPageTable) / sizeof(kPageTable[0]);
}

}  // namespace dsproamp::ui
