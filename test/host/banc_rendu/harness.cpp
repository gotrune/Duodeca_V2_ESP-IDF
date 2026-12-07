// Banc de rendu PC : vraies pages du firmware, TFT en mémoire, services simulés.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include "ui_widgets.hpp"
#include "ui_map_view.hpp"
#include "dspmap_service.hpp"
#include "gpio_ctrl.hpp"

static uint16_t FB[320][480];
int64_t g_now = 1000000;
int64_t esp_timer_get_time() { return g_now; }
BaseType_t xSemaphoreTake(SemaphoreHandle_t, TickType_t) { return pdTRUE; }
BaseType_t xSemaphoreGive(SemaphoreHandle_t) { return pdTRUE; }
int gpio_get_level(int) { return 1; }
#define spi_device_acquire_bus(a, b) ESP_OK
#define spi_device_release_bus(a) ((void)0)

namespace dsproamp::hal {
static bool b0, sp = true;
bool GpioCtrl::get_stm32_boot0() { return b0; }
esp_err_t GpioCtrl::toggle_stm32_boot0() { b0 = !b0; return 0; }
esp_err_t GpioCtrl::set_spdif_switch(bool v) { sp = v; return 0; }
bool GpioCtrl::get_spdif_switch() { return sp; }
esp_err_t GpioCtrl::set_backlight(uint8_t) { return 0; }
}
namespace dsproamp::amp {
static uint8_t R[2][kRegCount];
bool Tas5760mAmp::is_present(AmpIndex) const { return true; }
void Tas5760mAmp::get_cached_registers(uint8_t o[2][kRegCount]) const { std::memcpy(o, R, sizeof(R)); }
esp_err_t Tas5760mAmp::set_gain(uint8_t g, bool dig, AmpIndex a) {
    uint8_t &r = R[(int)a][dig ? 2 : 6];
    r = dig ? (r & ~0x30) | (g << 4) : (r & ~0x0C) | (g << 2); return 0; }
esp_err_t Tas5760mAmp::set_pwm_mode(uint8_t m) { for (auto &x : R) x[6] = (x[6] & ~0x70) | (m << 4); return 0; }
esp_err_t Tas5760mAmp::read_register(AmpIndex a, uint8_t r, uint8_t *o) { *o = R[(int)a][r]; return 0; }
AmpErrors Tas5760mAmp::read_errors(AmpIndex a) { AmpErrors e; e.ote = (a == AmpIndex::kAmp1); return e; }
esp_err_t Tas5760mAmp::reset_oce_error_all() { return 0; }
}

namespace dsproamp::ui {
static uint16_t swap_rgb565(uint16_t c) { return (uint16_t)((c >> 8) | (c << 8)); }
static bool g_oob = false;
St7796Spi::~St7796Spi() = default;
esp_err_t St7796Spi::send_data_locked(const uint8_t *, size_t, bool) { return 0; }
void St7796Spi::set_addr_window_and_ramwr_locked(int16_t, int16_t, int16_t, int16_t) {}
void St7796Spi::fill_screen(uint16_t c) { fill_rect(0, 0, 480, 320, c); }
void St7796Spi::fill_rect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t c) {
    for (int j = std::max<int>(y, 0); j < std::min(y + h, 320); ++j)
        for (int i = std::max<int>(x, 0); i < std::min(x + w, 480); ++i) FB[j][i] = c;
}
void St7796Spi::draw_pixel(int16_t x, int16_t y, uint16_t c) { fill_rect(x, y, 1, 1, c); }
void St7796Spi::draw_arc_gauge(int16_t cx, int16_t cy, int16_t ri, int16_t ro, int16_t a0, int16_t a1, float ae, uint16_t ca,
    uint16_t ci, uint16_t bg, int16_t rd, uint16_t cd, int16_t x0, int16_t y0, int16_t x1, int16_t y1) {
    for (int y = cy - ro - 2; y <= cy + ro + 2; ++y) for (int x = cx - ro - 2; x <= cx + ro + 2; ++x) {
        if (x0 >= 0 && (x < x0 || x > x1 || y < y0 || y > y1)) continue;
        float r = std::hypot(x - cx, y - cy), d = std::atan2(y - cy, x - cx) * 57.29578f; while (d < a0) d += 360;
        uint16_t c = bg; if (r <= rd) c = cd; else if (r >= ri && r <= ro && d <= a1) c = d <= ae ? ca : ci;
        draw_pixel(x, y, c); }
}
#include "extracted.inc"
bool Xpt2046Touch::is_calibration_valid(const uint16_t *) { return true; }
void Xpt2046Touch::get_calibration(uint16_t *) const {}
uint16_t Xpt2046Touch::read_raw_z() { return 0; }
bool Xpt2046Touch::valid_touch(uint16_t *, uint16_t *, uint16_t) { return false; }
void Xpt2046Touch::compute_calibration_from_corners(const int32_t *, uint16_t *) {}
void Xpt2046Touch::set_calibration(const uint16_t *) {}
}

using namespace dsproamp;
using namespace dsproamp::ui;

static audio::AudioManager AU; static bt::BtSubsystem BT; static cfg::ConfigManager CF; static dspmap::DspMapService MAP;
static amp::Tas5760mAmp AMP;
cfg::AppConfig &cfgref() { return CF.c; }
static St7796Spi TFT; static UiState S; static UiServices SV; static ThemeId TH = ThemeId::ObsidianGlow;
static PageId PG = PageId::Main;

void dump(const char *name) {
    std::string p = std::string("out/") + name + ".raw"; FILE *f = fopen(p.c_str(), "wb"); fwrite(FB, 1, sizeof(FB), f); fclose(f);
}
void draw(bool begin) {
    // Chemin réel du firmware : table des pages (ui_pages/page_table.cpp)
    UiDrivers d{&TFT, nullptr, nullptr};
    PageCtx ctx{TFT, get_theme(TH), S, SV, d, g_now / 1000};
    if (begin) page_ops(PG).begin(ctx); else page_ops(PG).update(ctx);
}
void frame() { g_now += 33000; if (S.pending_page_change) { PG = S.requested_page; S.pending_page_change = false; S.force_redraw = true; } bool b = S.force_redraw; S.force_redraw = false; draw(b); }
void go(PageId p) { request_page(S, p); frame(); frame(); }
void touch(int x, int y) {
    UiDrivers d{&TFT, nullptr, nullptr};
    PageCtx ctx{TFT, get_theme(TH), S, SV, d, g_now / 1000};
    page_ops(PG).touch(ctx, static_cast<int16_t>(x), static_cast<int16_t>(y));
    frame(); frame();
}
static int fails = 0;
void check(bool ok, const char *what) { printf("%s %s\n", ok ? "OK  " : "FAIL", what); fails += !ok; }
// Le rendu incrémental doit être identique au rendu complet
void same(const char *what) {
    static uint16_t A[320][480]; std::memcpy(A, FB, sizeof(FB)); draw(true); draw(false);
    int n = 0, fx = -1, fy = -1; for (int y = 0; y < 320; ++y) for (int x = 0; x < 480; ++x) if (A[y][x] != FB[y][x]) { if (!n) { fx = x; fy = y; } ++n; }
    char b[160]; snprintf(b, sizeof(b), "rendu partiel = complet : %s (%d px, 1er %d,%d)", what, n, fx, fy); check(n == 0, b);
}

int main() {
    SV.audio = &AU; SV.amps = &AMP; SV.bt = &BT; SV.config = &CF; SV.dsp_map = &MAP;
    amp::Tas5760mAmp *a = &AMP; (void)a; for (auto &r : amp::R) { r[1] = 0xFD; r[2] = 0x14; r[3] = 0x80; r[4] = r[5] = 0xCF; r[6] = 0x55; r[16] = 0xFF; r[17] = 0xFC; }
    dspmap::build_legacy_profile(MAP.prof); snprintf(MAP.prof.map_name, 32, "3EQ Comp"); MAP.prof.generation = 1;
    auto &c = CF.c; c.volume_general_db = -32.5f; snprintf(c.bt_name, 50, "Duodeca"); c.delays_ms[1] = 2.4f; AU.av[0] = AU.av[1] = -6;
    for (int k = 1; k <= 12; ++k) { c.eq_bands[k].freq = std::max(20.f, 100.f * k * k); c.eq_bands[k].state = dsp::EqState::Off; c.eq_bands[k].Q = 1.0f; }
    for (int k : {3, 5, 7, 9}) { c.eq_bands[k].state = dsp::EqState::On; c.eq_bands[k].boost = (k % 4 == 1) ? -4.f : 5.f; }
    float ff[6] = {20000, 20, 20000, 2500, 2500, 30};
    for (int k = 13; k <= 18; ++k) { auto &b = c.eq_bands[k]; b.freq = ff[k - 13]; b.Q = 0.71f; b.filter_type = (k % 2) ? dsp::FilterType::ButterworthLowpass : dsp::FilterType::ButterworthHighpass; }
    auto add = [&](int id, dspmap::CtrlFamily f, int grp, const char *l, float mn, float mx, float st, float v, float ratio = 2.5f) {
        dspmap::CtrlItem it; it.id = id; it.family = f; it.group = grp; it.min = mn; it.max = mx; it.step = st; it.comp_ratio = ratio; snprintf(it.label, 17, "%s", l); MAP.items.push_back(it); MAP.vals.push_back(v); };
    using F = dspmap::CtrlFamily;
    add(1, F::CompThreshold, 0, "Cp Amp1 G Seuil", -80, 0, 1, -12); add(2, F::GainDb, 0, "Cp Amp1 G Gain", -24, 24, .5f, 0);
    add(3, F::CompThreshold, 1, "Cp Amp1 D Seuil", -80, 0, 1, -12); add(4, F::GainDb, 1, "Cp Amp1 D Gain", -24, 24, .5f, 0);

    S.home.last_vol = -999; S.selected_eq_param = 3; PageId order[] = {PageId::Main};
    (void)order; map_view_refresh(SV);
    const char *T = "";
    auto shots = [&](const char *sfx) {
        struct { PageId p; const char *n; } L[] = {{PageId::Main, "main"}, {PageId::Eq, "eq"}, {PageId::Filters, "filt"}, {PageId::Comp, "comp"}, {PageId::Modules, "mod"}, {PageId::Delay, "dly"}, {PageId::AnalogVolume, "vol"}, {PageId::Config, "sys"}, {PageId::Amp, "amp"}, {PageId::Registers, "reg"}, {PageId::LcdConfig, "lcd"}, {PageId::BluetoothInfo, "bt"}, {PageId::General, "gen"}};
        for (auto &l : L) { go(l.p); std::string n = std::string(sfx) + l.n; dump(n.c_str()); }
    };
    (void)T;
    S.selected_param = param_id::kMainVolume; S.current_eq_index = 7;
    // Onglets
    go(PageId::Main);
    PageId want[6] = {PageId::Main, PageId::Eq, PageId::Filters, PageId::Comp, PageId::Delay, PageId::Config};
    for (int i = 5; i >= 0; --i) { touch(i * 80 + 40, 295); char b[40]; snprintf(b, 40, "onglet %d", i); check(PG == want[i], b); }
    // Compresseur en 1 appui
    touch(280, 295); check(PG == PageId::Comp, "compresseur en 1 appui");
    same("comp"); touch(445, 100); check(MAP.vals[0] == -11 && MAP.vals[2] == -11, "seuil + lie G+D"); same("comp +1");
    touch(215, 238); touch(200, 100); check(MAP.vals[0] == -12 && MAP.vals[2] == -11, "voie G seule"); same("comp G");
    touch(320, 238); check(S.comp.side == 1, "voie D"); same("comp D"); touch(420, 180); same("comp gain"); check(S.comp.field == 1, "gain selectionne");
    touch(420, 62); check(PG == PageId::NumericKeypad, "clavier seuil"); S.keypad.val[0] = 0; touch(70, 220); touch(400, 220); touch(180, 270); touch(400, 270);
    check(PG == PageId::Comp, "retour clavier"); printf("seuil D = %.1f\n", MAP.vals[2]);
    touch(420, 238); touch(320, 110); same("comp curseur");
    check(ctrl_view(SV).other_count == 0, "autres blocs vides"); touch(360, 25); check(PG == PageId::Comp, "segment vide inactif");
    // Autres blocs : 6 contrôles -> pagination
    add(10, F::FilterFreq, 5, "Coupure sub", 20, 20000, 5, 80); add(11, F::GainDb, 6, "Niveau sub", -80, 24, .5f, 0); add(12, F::Bool, 7, "Phase D", 0, 1, 1, 0);
    add(13, F::Bool, 8, "Mute Ana", 0, 1, 1, 0); add(14, F::CompThreshold, 9, "Comp sub Seuil", -80, 0, 1, -30, 4); ++MAP.gen;
    frame(); frame(); check(ctrl_view(SV).other_count == 4 && ctrl_view(SV).comp_count == 2, "classement des controles"); dump("comp2");
    touch(140, 235); check(S.comp.unit == 1, "compresseur suivant"); dump("comp_sub"); same("comp sub"); touch(140, 235);
    touch(360, 25); check(PG == PageId::Modules, "autres blocs"); touch(440, 75); check(MAP.vals[4] == 85, "coupure +"); touch(430, 180); check(MAP.vals[6] == 1, "bool"); same("modules");
    add(15, F::GainDb, 10, "Aigu G", -80, 24, .5f, 0); add(16, F::GainDb, 11, "Aigu D", -80, 24, .5f, 0); ++MAP.gen; frame(); frame(); dump("mod6");
    touch(440, 200); check(S.mod.first == 4, "page suivante"); same("modules p2"); touch(440, 100); check(S.mod.first == 0, "page precedente");
    // EQ
    go(PageId::Eq); same("eq"); for (int i = 0; i < 5; ++i) touch(420, 235); check(std::fabs(c.eq_bands[7].boost - 7.5f) < .01f, "eq gain +2.5"); same("eq gain");
    touch(60, 180); touch(420, 235); check(S.selected_eq_param == 2 && c.eq_bands[7].freq > 5000, "eq freq"); same("eq freq");
    touch(30, 235); check(c.eq_bands[7].state == dsp::EqState::Off, "eq interrupteur"); same("eq off"); touch(30, 235);
    touch(430, 135); check(S.current_eq_index == 1, "bascule 7-12 -> 1-6"); same("eq groupe 1-6"); touch(95, 135); check(S.current_eq_index == 2, "vignette bande 2"); touch(30, 135); check(S.current_eq_index == 1, "vignette bande 1"); same("eq bande 1"); touch(60, 180); check(PG == PageId::NumericKeypad, "2e toucher = clavier");
    touch(400, 270); check(PG == PageId::Eq, "retour eq");
    // Filtres
    go(PageId::Filters); same("filtres"); touch(420, 235); check(S.flt.side == 1 && c.eq_bands[17].freq > 2700, "PB Amp1 +"); same("filtres +");
    touch(240, 25); check(S.flt.line == 1, "voie Ampli 2"); same("filtres amp2"); touch(50, 195); check(S.flt.side == 0 && S.flt.field == 5, "type selectionne"); touch(50, 195); same("filtres type");
    check(c.eq_bands[16].filter_type == dsp::FilterType::BesselLowpass, "type suivant"); touch(200, 130); check(c.eq_bands[16].state == dsp::EqState::Off, "filtre off"); same("filtres off");
    touch(120, 160); touch(120, 160); check(PG == PageId::NumericKeypad && S.keypad.return_page == PageId::Filters, "clavier filtre"); touch(290, 270); check(PG == PageId::Filters, "retour filtres");
    c.eq_bands[16].filter_type = dsp::FilterType::ButterworthHighpass; c.eq_bands[16].state = dsp::EqState::On; S.flt.line = 0;
    // Sorties
    go(PageId::Delay); same("delais"); touch(440, 170); check(std::fabs(c.delays_ms[1] - 2.5f) < .01f, "delai +0.1"); same("delais +"); touch(240, 100); same("delais curseur");
    touch(360, 25); check(PG == PageId::AnalogVolume, "segment volumes"); same("volumes"); touch(440, 100); check(AU.av[0] == -5.5f && AU.av[1] == -5.5f, "vol lies"); touch(240, 235); same("volumes separes"); touch(240, 235);
    // Systeme
    go(PageId::Config); touch(100, 40); check(PG == PageId::Amp, "tuile ampli"); touch(100, 80); touch(300, 130); same("ampli"); touch(430, 235); check(PG == PageId::Registers, "REG"); same("registres"); touch(30, 25); check(PG == PageId::Amp, "retour registres"); touch(30, 25); check(PG == PageId::Config, "retour ampli");
    touch(300, 40); check(PG == PageId::BluetoothInfo, "tuile BT"); touch(430, 85); check(PG == PageId::AzertyKeyboard, "EDIT nom BT"); touch(60, 260); check(PG == PageId::BluetoothInfo, "retour clavier BT"); touch(30, 25);
    touch(100, 130); check(PG == PageId::LcdConfig, "tuile ecran"); touch(440, 100); check(c.lcd.brightness == 125, "luminosite +"); touch(440, 165); same("ecran"); touch(30, 25);
    touch(300, 130); check(PG == PageId::General, "tuile general"); touch(400, 80); same("general"); touch(30, 25); touch(100, 215); check(S.requested_page == PageId::Calib, "tuile calibration"); PG = PageId::Config;
    // Accueil
    go(PageId::Main); touch(440, 55); check(c.volume_general_db == -32.0f, "volume +"); S.selected_param = param_id::kMainComp; frame(); dump("main_ir"); same("accueil focus IR"); S.selected_param = param_id::kMainVolume; frame(); same("accueil");
    S.selected_eq_param = 3; S.current_eq_index = 7; S.flt.side = 1; S.flt.field = 2; S.comp.unit = 0; S.comp.side = 2; S.comp.field = 0;
    shots("o_"); TH = ThemeId::Classic; shots("c_");
    // Map sans rien
    TH = ThemeId::ObsidianGlow; MAP.prof.item_count = 0; ++MAP.prof.generation; MAP.items.clear(); MAP.vals.clear(); ++MAP.gen; map_view_refresh(SV);
    go(PageId::Main); dump("main_vide"); for (int i = 1; i < 5; ++i) touch(i * 80 + 40, 295); check(PG == PageId::Main, "map vide : onglets inactifs"); touch(440, 295); check(PG == PageId::Config, "map vide : systeme");
    {
        bool unique = true;
        for (int i = 0; i <= static_cast<int>(PageId::Comp); ++i) {
            const PageId id = static_cast<PageId>(i);
            if (page_ops(id).id != id) unique = false;
        }
        check(unique && page_table_size() == static_cast<size_t>(PageId::Comp) + 1,
              "table des pages : chaque page presente une seule fois");
    }
    // Confirmation d'appairage Bluetooth (code a 6 chiffres)
    for (ThemeId th : {ThemeId::ObsidianGlow, ThemeId::Classic}) {
        draw_pairing_screen(TFT, get_theme(th), 123456, 0);
        dump(th == ThemeId::ObsidianGlow ? "o_pair" : "c_pair");
    }
    draw_pairing_buttons(TFT, get_theme(ThemeId::ObsidianGlow), 1); dump("o_pair_refuse");
    check(pairing_screen_hit(130, 254) == 0 && pairing_screen_hit(350, 254) == 1 && pairing_screen_hit(240, 160) == -1,
          "appairage : zones ACCEPTER / REFUSER");
    printf("\n%d echec(s)\n", fails); return fails != 0;
}
