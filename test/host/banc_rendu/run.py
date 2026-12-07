"""Banc de rendu de l'écran TFT : compile les vraies pages du firmware sur le PC (TFT en mémoire,
services simulés), joue des touchers, vérifie que le rendu partiel est identique au rendu complet
et produit rendu_o.png / rendu_c.png (thèmes Obsidian / Classic).

Usage : python run.py   (g++ WinLibs, Pillow). Fichiers générés ignorés par git (.gitignore).
"""
import pathlib, subprocess, glob, os, sys
from PIL import Image
H = pathlib.Path(__file__).resolve().parent
FW = H.parents[2]  # ESP-IDF/ (banc dans ESP-IDF/test/host/banc_rendu)
C = FW/'components'; U = C/'display_ui'
import shutil
# Compilateur : $CXX, installation WinLibs (winget, hors PATH), puis g++ du PATH (intégration continue)
_winlibs = glob.glob(os.path.expandvars(r"%LOCALAPPDATA%\Microsoft\WinGet\Packages\BrechtSanders*\mingw64\bin\g++.exe"))
GXX = os.environ.get("CXX") or (_winlibs[0] if _winlibs else shutil.which("g++"))
if not GXX:
    sys.exit("g++ introuvable (installer WinLibs : winget install BrechtSanders.WinLibs.POSIX.UCRT)")
f = H/'fake'
def w(n, t): p = f/n; p.parent.mkdir(parents=True, exist_ok=True); p.write_text(t, encoding='utf8')
P = '#pragma once\n'
w('sdkconfig.h', P+'#define CONFIG_DSPROAMP_HW_TFT_TOUCH 1\n#define CONFIG_DSPROAMP_BT_DEFAULT_NAME "Duodeca"\n')
w('freertos/FreeRTOS.h', P+'#include <cstdint>\ntypedef int BaseType_t; typedef unsigned UBaseType_t; typedef uint32_t TickType_t; typedef void *TaskHandle_t; typedef struct{int d;} portMUX_TYPE;\n#define portMUX_INITIALIZER_UNLOCKED {0}\n#define portMAX_DELAY 0xFFFFFFFFu\n#define pdTRUE 1\n#define pdFALSE 0\n#define pdMS_TO_TICKS(m) (m)\n')
w('freertos/queue.h', P+'typedef void *QueueHandle_t;\ninline int xQueueSend(QueueHandle_t, const void *, unsigned) { return 0; }\n'); w('freertos/task.h', P+'#include "freertos/FreeRTOS.h"\n')
w('freertos/semphr.h', P+'#include "freertos/FreeRTOS.h"\ntypedef void *SemaphoreHandle_t; BaseType_t xSemaphoreTake(SemaphoreHandle_t, TickType_t); BaseType_t xSemaphoreGive(SemaphoreHandle_t);\n')
w('esp_err.h', P+'typedef int esp_err_t;\n#define ESP_OK 0\n#define ESP_FAIL -1\n#define ESP_ERR_NOT_FOUND 0x105\n')
w('esp_timer.h', P+'#include <cstdint>\nint64_t esp_timer_get_time();\n')
w('driver/i2c_types.h', P+'typedef void *i2c_master_dev_handle_t; typedef void *i2c_master_bus_handle_t;\n'); w('driver/i2c_master.h', P+'#include "driver/i2c_types.h"\n')
w('driver/spi_master.h', P+'typedef void *spi_device_handle_t;\n'); w('driver/gpio.h', P+'int gpio_get_level(int);\n')
w('board_pins.hpp', P+'namespace dsproamp::pins { constexpr int kStm32FrHsb = 34, kStm32FrLsb = 35; }\n')
w('config_manager.hpp', P+'#include "config_schema.hpp"\n#include "freertos/semphr.h"\nnamespace dsproamp::cfg { class ConfigManager { public: AppConfig c; const AppConfig &config() const { return c; } void mark_dirty(SaveMask) {}\n template <typename F> esp_err_t update(SaveMask, F &&f, uint32_t = 0) { f(c); return 0; }\n template <typename F> bool read(F &&f, uint32_t = 0) const { f(c); return true; }\n bool snapshot(AppConfig &o, uint32_t = 0) const { o = c; return true; } }; }\n')
w('audio_manager.hpp', P+'''#include "adau1701.hpp"
#include "config_manager.hpp"
#include "tas5760m.hpp"
dsproamp::cfg::AppConfig &cfgref();
namespace dsproamp::audio {
enum class AudioSource : uint8_t { Analog, Bluetooth, Usb, Spdif }; enum class SampleRate : uint8_t { Rate44k1, Rate48k, Rate88k2, Rate96k };
class AudioManager { public: float av[2] = {0, 0};
 esp_err_t select_source(AudioSource s) { cfgref().src = (uint8_t)s; return 0; }
 esp_err_t set_volume_balance(float v, float b) { cfgref().volume_general_db = v; cfgref().balance_db = b; return 0; }
 SampleRate current_sample_rate() const { return (SampleRate)cfgref().framerate; }
 esp_err_t select_sample_rate(SampleRate r, bool) { cfgref().framerate = (uint8_t)r; return 0; }
 esp_err_t apply_eq_band(uint8_t i, const dsp::EqBandConfig &b) { cfgref().eq_bands[i] = b; return 0; }
 esp_err_t set_delay_ms(uint8_t c, float v) { cfgref().delays_ms[c - 1] = v; return 0; }
 esp_err_t set_analog_volume_db(uint8_t m, float v) { for (int i = 0; i < 2; ++i) if (m >> i & 1) av[i] = v; return 0; }
 bool analog_volume_db(uint8_t c, float &o) const { o = av[c]; return true; }
 static float rate_to_hz(SampleRate r) { const float f[4] = {44100, 48000, 88200, 96000}; return f[(int)r]; } }; }
''')
w('bt_subsystem.hpp', P+'''#include <cstdio>
#include <cstdint>
namespace dsproamp::bt { struct BtMetadata { char title[128] = {}; char artist[128] = {}; char album[128] = {}; };
class BtSubsystem { public: bool is_a2dp_connected() { return true; } bool is_a2dp_streaming() { return true; } bool is_ble_connected() { return true; } bool is_spp_connected() { return false; }
 bool get_metadata(BtMetadata &m) { snprintf(m.title, 99, "Titre du morceau"); snprintf(m.artist, 99, "Artiste"); snprintf(m.album, 99, "Album"); return true; }
 void get_device_mac(char (&o)[18]) { snprintf(o, 18, "00:00:00:00:00:00"); } void restart_with_name(const char *) {}
 uint32_t pair_s = 87; uint32_t pairing_seconds_left() const { return pair_s; } bool is_pairing_open() const { return pair_s > 0; }
 void open_pairing_window(uint32_t s = 120) { pair_s = s; } void close_pairing_window() { pair_s = 0; } }; }
''')
w('dspmap_service.hpp', P+'''#include <vector>
#include "adau1701.hpp"
#include "ctrl_table.hpp"
#include "hmi_profile.hpp"
#include "esp_err.h"
namespace dsproamp::dspmap { class DspMapService { public: HmiProfile prof; std::vector<CtrlItem> items; std::vector<float> vals; uint32_t gen = 1;
 uint32_t hmi_generation() const { return prof.generation; } void hmi_snapshot(HmiProfile &o) const { o = prof; }
 uint32_t ctrl_generation() const { return gen; } uint8_t ctrl_count() const { return (uint8_t)items.size(); }
 bool ctrl_at(uint8_t i, CtrlItem &o, float &v) const { if (i >= items.size()) return false; o = items[i]; v = vals[i]; return true; }
 esp_err_t ctrl_set(uint16_t id, float v) { for (size_t i = 0; i < items.size(); ++i) if (items[i].id == id) { vals[i] = v < items[i].min ? items[i].min : v > items[i].max ? items[i].max : v; return 0; } return ESP_ERR_NOT_FOUND; } }; }
''')
src = (U/'src/st7796_spi.cpp').read_text(encoding='utf8')
font = src[src.index('constexpr uint8_t kFont5x7'):]; font = font[:font.index('// --- fin police ---')]
prims = src[src.index('void St7796Spi::draw_fast_hline'):src.index('void St7796Spi::draw_arc_gauge')]
txt = src[src.index('int16_t St7796Spi::text_width('):src.index('#else  // CONFIG_DSPROAMP_HW_LCD_2X16')]
i = txt.index('    if (!initialized_'); txt = txt[:i] + txt[txt.index('    }\n', i)+6:]
txt = txt.replace('const bool fast_cell_dma = ', 'const bool fast_cell_dma = false && ')
(H/'extracted.inc').write_text(font+'\n'+prims+'\n'+txt, encoding='utf8')
(H/'out').mkdir(exist_ok=True)
inc = ['fake', U/'include', U/'src', C/'adau1701_dsp/include', C/'dsp_map/include', C/'tas5760m_amp/include', C/'duodeca_types/include', C/'board_hal/include', C/'config_manager/include', '.']
srcs = ['harness.cpp'] + [U/'src'/n for n in ('ui_widgets.cpp','ui_components.cpp','ui_theme.cpp','ui_map_view.cpp','ui_pages/pages_dsp.cpp','ui_pages/pages_main_audio.cpp','ui_pages/pages_config_diag.cpp','ui_pages/pages_modules.cpp','ui_pages/pages_calib_keyboards.cpp','ui_pages/page_table.cpp', 'ui_actions.cpp')] + [C/'adau1701_dsp/src/biquad_calculator.cpp', C/'dsp_map/src/ctrl_table.cpp', C/'dsp_map/src/filter_codec.cpp', C/'dsp_map/src/hmi_profile.cpp', C/'dsp_map/src/dspmap_format.cpp', U/'src/xpt2046_touch.cpp']
srcs = [s for s in srcs if 'xpt2046' not in str(s)]
env = dict(os.environ, PATH=os.path.dirname(GXX)+os.pathsep+os.environ['PATH'])
r = subprocess.run([GXX, '-std=c++17', '-O1', '-g', '-w', '-o', 'h.exe', '-static'] + [f'-I{x}' for x in inc] + [str(s) for s in srcs], cwd=H, env=env, capture_output=True, text=True, errors='replace')
print(r.stderr[:5000])
if r.returncode: sys.exit(1)
r = subprocess.run([str(H/'h.exe')], cwd=H, env=env, capture_output=True, text=True, errors='replace'); print('\n'.join(l for l in r.stdout.splitlines() if not l.startswith('OK'))); print(r.stdout.count('OK  '), 'ok', r.returncode)
if r.returncode: sys.exit(1)  # au moins un échec : code de sortie pour l'intégration continue
def img(n):
    b = (H/'out'/f'{n}.raw').read_bytes(); im = Image.new('RGB', (480, 320)); px = []
    for k in range(0, len(b), 2):
        v = b[k] | b[k+1] << 8; px.append(((v>>11)*255//31, (v>>5&63)*255//63, (v&31)*255//31))
    im.putdata(px); return im
for th in 'oc':
    N = [th+'_'+n for n in ('main','eq','filt','comp','mod','dly','vol','sys','amp','reg','lcd','bt','gen')] + (['main_ir','main_vide','comp2','comp_sub','mod6'] if th=='o' else [])
    sh = Image.new('RGB', (1970, ((len(N)+3)//4)*330+10), (58,60,66))
    for k, n in enumerate(N): sh.paste(img(n), (10+k%4*490, 10+k//4*330))
    sh.save(H/f'rendu_{th}.png')
