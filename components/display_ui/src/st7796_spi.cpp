#include "display_ui.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include "board_pins.hpp"
#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_memory_utils.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "soc/gpio_struct.h"
#include "ui_debug.hpp"

namespace dsproamp::ui {

namespace {
constexpr const char *kTag = "st7796_spi";
}  // namespace

#if defined(CONFIG_DSPROAMP_HW_TFT_TOUCH)

namespace {
bool s_spi_bus_initialized = false;

// Police ASCII 5x7 standard (Adafruit GLCD, codes 0x20..0x7E) stockée en Flash (.rodata)
constexpr uint8_t kFont5x7[95][5] = {
    {0x00, 0x00, 0x00, 0x00, 0x00},  // 0x20 ' '
    {0x00, 0x00, 0x5F, 0x00, 0x00},  // 0x21 '!'
    {0x00, 0x07, 0x00, 0x07, 0x00},  // 0x22 '"'
    {0x14, 0x7F, 0x14, 0x7F, 0x14},  // 0x23 '#'
    {0x24, 0x2A, 0x7F, 0x2A, 0x12},  // 0x24 '$'
    {0x23, 0x13, 0x08, 0x64, 0x62},  // 0x25 '%'
    {0x36, 0x49, 0x56, 0x20, 0x50},  // 0x26 '&'
    {0x00, 0x08, 0x07, 0x03, 0x00},  // 0x27 '''
    {0x00, 0x1C, 0x22, 0x41, 0x00},  // 0x28 '('
    {0x00, 0x41, 0x22, 0x1C, 0x00},  // 0x29 ')'
    {0x2A, 0x1C, 0x7F, 0x1C, 0x2A},  // 0x2A '*'
    {0x08, 0x08, 0x3E, 0x08, 0x08},  // 0x2B '+'
    {0x00, 0x80, 0x70, 0x30, 0x00},  // 0x2C ','
    {0x08, 0x08, 0x08, 0x08, 0x08},  // 0x2D '-'
    {0x00, 0x00, 0x60, 0x60, 0x00},  // 0x2E '.'
    {0x20, 0x10, 0x08, 0x04, 0x02},  // 0x2F '/'
    {0x3E, 0x51, 0x49, 0x45, 0x3E},  // 0x30 '0'
    {0x00, 0x42, 0x7F, 0x40, 0x00},  // 0x31 '1'
    {0x72, 0x49, 0x49, 0x49, 0x46},  // 0x32 '2'
    {0x21, 0x41, 0x49, 0x4D, 0x33},  // 0x33 '3'
    {0x18, 0x14, 0x12, 0x7F, 0x10},  // 0x34 '4'
    {0x27, 0x45, 0x45, 0x45, 0x39},  // 0x35 '5'
    {0x3C, 0x4A, 0x49, 0x49, 0x31},  // 0x36 '6'
    {0x41, 0x21, 0x11, 0x09, 0x07},  // 0x37 '7'
    {0x36, 0x49, 0x49, 0x49, 0x36},  // 0x38 '8'
    {0x46, 0x49, 0x49, 0x29, 0x1E},  // 0x39 '9'
    {0x00, 0x00, 0x14, 0x00, 0x00},  // 0x3A ':'
    {0x00, 0x40, 0x34, 0x00, 0x00},  // 0x3B ';'
    {0x00, 0x08, 0x14, 0x22, 0x41},  // 0x3C '<'
    {0x14, 0x14, 0x14, 0x14, 0x14},  // 0x3D '='
    {0x00, 0x41, 0x22, 0x14, 0x08},  // 0x3E '>'
    {0x02, 0x01, 0x59, 0x09, 0x06},  // 0x3F '?'
    {0x3E, 0x41, 0x5D, 0x59, 0x4E},  // 0x40 '@'
    {0x7C, 0x12, 0x11, 0x12, 0x7C},  // 0x41 'A'
    {0x7F, 0x49, 0x49, 0x49, 0x36},  // 0x42 'B'
    {0x3E, 0x41, 0x41, 0x41, 0x22},  // 0x43 'C'
    {0x7F, 0x41, 0x41, 0x41, 0x3E},  // 0x44 'D'
    {0x7F, 0x49, 0x49, 0x49, 0x41},  // 0x45 'E'
    {0x7F, 0x09, 0x09, 0x09, 0x01},  // 0x46 'F'
    {0x3E, 0x41, 0x41, 0x51, 0x73},  // 0x47 'G'
    {0x7F, 0x08, 0x08, 0x08, 0x7F},  // 0x48 'H'
    {0x00, 0x41, 0x7F, 0x41, 0x00},  // 0x49 'I'
    {0x20, 0x40, 0x41, 0x3F, 0x01},  // 0x4A 'J'
    {0x7F, 0x08, 0x14, 0x22, 0x41},  // 0x4B 'K'
    {0x7F, 0x40, 0x40, 0x40, 0x40},  // 0x4C 'L'
    {0x7F, 0x02, 0x1C, 0x02, 0x7F},  // 0x4D 'M'
    {0x7F, 0x04, 0x08, 0x10, 0x7F},  // 0x4E 'N'
    {0x3E, 0x41, 0x41, 0x41, 0x3E},  // 0x4F 'O'
    {0x7F, 0x09, 0x09, 0x09, 0x06},  // 0x50 'P'
    {0x3E, 0x41, 0x51, 0x21, 0x5E},  // 0x51 'Q'
    {0x7F, 0x09, 0x19, 0x29, 0x46},  // 0x52 'R'
    {0x26, 0x49, 0x49, 0x49, 0x32},  // 0x53 'S'
    {0x03, 0x01, 0x7F, 0x01, 0x03},  // 0x54 'T'
    {0x3F, 0x40, 0x40, 0x40, 0x3F},  // 0x55 'U'
    {0x1F, 0x20, 0x40, 0x20, 0x1F},  // 0x56 'V'
    {0x3F, 0x40, 0x38, 0x40, 0x3F},  // 0x57 'W'
    {0x63, 0x14, 0x08, 0x14, 0x63},  // 0x58 'X'
    {0x03, 0x04, 0x78, 0x04, 0x03},  // 0x59 'Y'
    {0x61, 0x59, 0x49, 0x4D, 0x43},  // 0x5A 'Z'
    {0x00, 0x7F, 0x41, 0x41, 0x41},  // 0x5B '['
    {0x02, 0x04, 0x08, 0x10, 0x20},  // 0x5C '\'
    {0x00, 0x41, 0x41, 0x41, 0x7F},  // 0x5D ']'
    {0x04, 0x02, 0x01, 0x02, 0x04},  // 0x5E '^'
    {0x40, 0x40, 0x40, 0x40, 0x40},  // 0x5F '_'
    {0x00, 0x03, 0x07, 0x08, 0x00},  // 0x60 '`'
    {0x20, 0x54, 0x54, 0x78, 0x40},  // 0x61 'a'
    {0x7F, 0x28, 0x44, 0x44, 0x38},  // 0x62 'b'
    {0x38, 0x44, 0x44, 0x44, 0x28},  // 0x63 'c'
    {0x38, 0x44, 0x44, 0x28, 0x7F},  // 0x64 'd'
    {0x38, 0x54, 0x54, 0x54, 0x18},  // 0x65 'e'
    {0x00, 0x08, 0x7E, 0x09, 0x02},  // 0x66 'f'
    {0x18, 0xA4, 0xA4, 0x9C, 0x78},  // 0x67 'g'
    {0x7F, 0x08, 0x04, 0x04, 0x78},  // 0x68 'h'
    {0x00, 0x44, 0x7D, 0x40, 0x00},  // 0x69 'i'
    {0x20, 0x40, 0x40, 0x3D, 0x00},  // 0x6A 'j'
    {0x7F, 0x10, 0x28, 0x44, 0x00},  // 0x6B 'k'
    {0x00, 0x41, 0x7F, 0x40, 0x00},  // 0x6C 'l'
    {0x7C, 0x04, 0x78, 0x04, 0x78},  // 0x6D 'm'
    {0x7C, 0x08, 0x04, 0x04, 0x78},  // 0x6E 'n'
    {0x38, 0x44, 0x44, 0x44, 0x38},  // 0x6F 'o'
    {0xFC, 0x18, 0x24, 0x24, 0x18},  // 0x70 'p'
    {0x18, 0x24, 0x24, 0x18, 0xFC},  // 0x71 'q'
    {0x7C, 0x08, 0x04, 0x04, 0x08},  // 0x72 'r'
    {0x48, 0x54, 0x54, 0x54, 0x24},  // 0x73 's'
    {0x04, 0x04, 0x3F, 0x44, 0x24},  // 0x74 't'
    {0x3C, 0x40, 0x40, 0x20, 0x7C},  // 0x75 'u'
    {0x1C, 0x20, 0x40, 0x20, 0x1C},  // 0x76 'v'
    {0x3C, 0x40, 0x30, 0x40, 0x3C},  // 0x77 'w'
    {0x44, 0x28, 0x10, 0x28, 0x44},  // 0x78 'x'
    {0x4C, 0x90, 0x90, 0x90, 0x7C},  // 0x79 'y'
    {0x44, 0x64, 0x54, 0x4C, 0x44},  // 0x7A 'z'
    {0x00, 0x08, 0x36, 0x41, 0x00},  // 0x7B '{'
    {0x00, 0x00, 0x77, 0x00, 0x00},  // 0x7C '|'
    {0x00, 0x41, 0x36, 0x08, 0x00},  // 0x7D '}'
    {0x02, 0x01, 0x02, 0x04, 0x02},  // 0x7E '~'
};

// Glyphes accentués du français (codes internes 0x80.., produits par utf8_to_ascii).
// Colonnes de 8 bits, bit 0 = ligne du haut ; minuscules sur les lignes 2..6, accent en 0..1.
constexpr uint8_t kAccentFirst = 0x80;
constexpr uint8_t kFontAccents[][5] = {
    {0x38, 0x54, 0x56, 0x55, 0x18},  // 0x80 'é'
    {0x38, 0x55, 0x56, 0x54, 0x18},  // 0x81 'è'
    {0x38, 0x56, 0x55, 0x56, 0x18},  // 0x82 'ê'
    {0x38, 0x55, 0x54, 0x55, 0x18},  // 0x83 'ë'
    {0x20, 0x55, 0x56, 0x54, 0x78},  // 0x84 'à'
    {0x20, 0x56, 0x55, 0x56, 0x78},  // 0x85 'â'
    {0x38, 0x44, 0xC4, 0x44, 0x20},  // 0x86 'ç'
    {0x38, 0x46, 0x45, 0x46, 0x38},  // 0x87 'ô'
    {0x00, 0x46, 0x7D, 0x42, 0x00},  // 0x88 'î'
    {0x00, 0x45, 0x7C, 0x41, 0x00},  // 0x89 'ï'
    {0x3C, 0x41, 0x42, 0x20, 0x7C},  // 0x8A 'ù'
    {0x3C, 0x42, 0x41, 0x22, 0x7C},  // 0x8B 'û'
    {0x7C, 0x54, 0x56, 0x55, 0x44},  // 0x8C 'É' (petite capitale)
    {0x7C, 0x55, 0x56, 0x54, 0x44},  // 0x8D 'È' (petite capitale)
    {0x3E, 0x41, 0xC1, 0x41, 0x22},  // 0x8E 'Ç'
};
constexpr uint8_t kAccentCount = sizeof(kFontAccents) / sizeof(kFontAccents[0]);

/** Glyphe 5x7 d'un octet produit par utf8_to_ascii (ASCII imprimable ou code accent 0x80..). */
inline const uint8_t *glyph_for(uint8_t ch) {
    if (ch >= kAccentFirst && ch < kAccentFirst + kAccentCount) {
        return kFontAccents[ch - kAccentFirst];
    }
    return kFont5x7[(ch >= 0x20 && ch <= 0x7E) ? (ch - 0x20) : 0];
}

/**
 * UTF-8 -> un octet par caractère affiché : ASCII tel quel, accents français vers les codes
 * 0x80.. de kFontAccents (sinon lettre de base), autres caractères -> espace.
 */
size_t utf8_to_ascii(const char *src, char *dst, size_t max_out) {
    if (src == nullptr || dst == nullptr || max_out == 0) {
        return 0;
    }
    size_t i = 0;
    size_t o = 0;
    while (src[i] != '\0' && o + 1 < max_out) {
        const uint8_t c = static_cast<uint8_t>(src[i]);
        if (c >= 0x20 && c <= 0x7E) {
            dst[o++] = static_cast<char>(c);
            ++i;
        } else if (c == 0xC3 && src[i + 1] != '\0') {
            const uint8_t n = static_cast<uint8_t>(src[i + 1]);
            uint8_t mapped = ' ';
            switch (n) {
                case 0xA9: mapped = 0x80; break;  // é
                case 0xA8: mapped = 0x81; break;  // è
                case 0xAA: mapped = 0x82; break;  // ê
                case 0xAB: mapped = 0x83; break;  // ë
                case 0xA0: mapped = 0x84; break;  // à
                case 0xA2: mapped = 0x85; break;  // â
                case 0xA7: mapped = 0x86; break;  // ç
                case 0xB4: mapped = 0x87; break;  // ô
                case 0xAE: mapped = 0x88; break;  // î
                case 0xAF: mapped = 0x89; break;  // ï
                case 0xB9: mapped = 0x8A; break;  // ù
                case 0xBB: mapped = 0x8B; break;  // û
                case 0x89: mapped = 0x8C; break;  // É
                case 0x88: mapped = 0x8D; break;  // È
                case 0x87: mapped = 0x8E; break;  // Ç
                case 0x8A: case 0x8B: mapped = 'E'; break;
                case 0xA4: mapped = 'a'; break;
                case 0x80: case 0x82: case 0x84: mapped = 'A'; break;
                case 0x8E: case 0x8F: mapped = 'I'; break;
                case 0xB6: mapped = 'o'; break;
                case 0x94: case 0x96: mapped = 'O'; break;
                case 0xBC: mapped = 'u'; break;
                case 0x99: case 0x9B: case 0x9C: mapped = 'U'; break;
                default: mapped = ' '; break;
            }
            dst[o++] = static_cast<char>(mapped);
            i += 2;
        } else if ((c & 0xE0U) == 0xC0U && src[i + 1] != '\0') {
            dst[o++] = ' ';
            i += 2;
        } else if ((c & 0xF0U) == 0xE0U && src[i + 1] != '\0' && src[i + 2] != '\0') {
            dst[o++] = ' ';
            i += 3;
        } else if ((c & 0xF8U) == 0xF0U && src[i + 1] != '\0' &&
                   src[i + 2] != '\0' && src[i + 3] != '\0') {
            dst[o++] = ' ';
            i += 4;
        } else {
            if (c < 0x20) {
                dst[o++] = ' ';
            }
            ++i;
        }
    }
    dst[o] = '\0';
    return o;
}
// --- fin police ---

inline uint16_t swap_rgb565(uint16_t color) {
    return static_cast<uint16_t>((color >> 8) | (color << 8));
}

// Exécuté dans le contexte ISR SPI : écriture directe registre GPIO en IRAM sans appel Flash
IRAM_ATTR void st7796_spi_pre_transfer_cb(spi_transaction_t *t) {
    const bool dc_high = (reinterpret_cast<uintptr_t>(t->user) != 0);
    constexpr uint32_t kDcPin = static_cast<uint32_t>(pins::kTftDc);
    if constexpr (kDcPin < 32U) {
        if (dc_high) {
            GPIO.out_w1ts = (1UL << kDcPin);
        } else {
            GPIO.out_w1tc = (1UL << kDcPin);
        }
    } else {
        if (dc_high) {
            GPIO.out1_w1ts.val = (1UL << (kDcPin - 32U));
        } else {
            GPIO.out1_w1tc.val = (1UL << (kDcPin - 32U));
        }
    }
    // Synchronise le pont APB GPIO avant le front CS=0 / SCLK généré par spi_ll_user_start
    (void)GPIO.in;
}

esp_err_t push_color_repeat_locked(spi_device_handle_t dev, uint16_t *dma_buf,
                                  uint16_t color, uint32_t count) {
    if (dev == nullptr || dma_buf == nullptr || count == 0) {
        return ESP_OK;
    }
    if (count <= 2) {
        spi_transaction_t t = {};
        t.length = count * 16U;
        t.flags = SPI_TRANS_USE_TXDATA;
        t.tx_data[0] = static_cast<uint8_t>((color >> 8) & 0xFF);
        t.tx_data[1] = static_cast<uint8_t>(color & 0xFF);
        t.tx_data[2] = t.tx_data[0];
        t.tx_data[3] = t.tx_data[1];
        t.user = reinterpret_cast<void *>(uintptr_t{1});
        esp_err_t err = spi_device_polling_transmit(dev, &t);
        dbg::record_spi_tx(count * 2U, false);
        dbg::record_spi_err("repeat_tiny", err, count * 2U);
        return err;
    }

    const uint16_t be = swap_rgb565(color);
    const uint32_t fill_n = std::min<uint32_t>(count, St7796Spi::kDmaBufPixels);
    for (uint32_t i = 0; i < fill_n; ++i) {
        dma_buf[i] = be;
    }

    uint32_t rem = count;
    while (rem > 0) {
        const uint32_t chunk = std::min<uint32_t>(rem, St7796Spi::kDmaBufPixels);
        const bool keep_cs = (rem > chunk);
        const size_t bytes = static_cast<size_t>(chunk) * sizeof(uint16_t);
        spi_transaction_t t = {};
        t.length = chunk * 16U;
        t.tx_buffer = dma_buf;
        t.flags = keep_cs ? SPI_TRANS_CS_KEEP_ACTIVE : 0U;
        t.user = reinterpret_cast<void *>(uintptr_t{1});
        esp_err_t err = (bytes <= 512U) ? spi_device_polling_transmit(dev, &t)
                                        : spi_device_transmit(dev, &t);
        dbg::record_spi_tx(bytes, bytes > 512U);
        dbg::record_spi_err("repeat_chunk", err, bytes);
        if (err != ESP_OK) {
            return err;
        }
        rem -= chunk;
    }
    return ESP_OK;
}

}  // namespace

St7796Spi::~St7796Spi() {
    deinit();
}

esp_err_t St7796Spi::init() {
    if (initialized_) {
        return ESP_OK;
    }

    // Garantir TFT_CS (GPIO 15) et TOUCH_CS (GPIO 32) à l'état haut avant toute
    // initialisation SPI pour éviter qu'un esclave ne flotte bas sur le bus partagé.
    gpio_set_level(pins::kTftCs, 1);
    gpio_set_level(pins::kTouchCs, 1);
    gpio_config_t cs_cfg = {};
    cs_cfg.pin_bit_mask = (1ULL << static_cast<uint32_t>(pins::kTftCs)) |
                          (1ULL << static_cast<uint32_t>(pins::kTouchCs));
    cs_cfg.mode = GPIO_MODE_OUTPUT;
    cs_cfg.pull_up_en = GPIO_PULLUP_ENABLE;
    cs_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    cs_cfg.intr_type = GPIO_INTR_DISABLE;
    esp_err_t err = gpio_config(&cs_cfg);
    if (err != ESP_OK) {
        return err;
    }

    gpio_set_level(pins::kTftDc, 1);
    gpio_config_t dc_cfg = {};
    dc_cfg.pin_bit_mask = (1ULL << static_cast<uint32_t>(pins::kTftDc));
    dc_cfg.mode = GPIO_MODE_OUTPUT;
    dc_cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    dc_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    dc_cfg.intr_type = GPIO_INTR_DISABLE;
    err = gpio_config(&dc_cfg);
    if (err != ESP_OK) {
        return err;
    }
    (void)gpio_set_drive_capability(pins::kTftDc, GPIO_DRIVE_CAP_3);

    if (!s_spi_bus_initialized) {
        spi_bus_config_t bus_cfg = {};
        bus_cfg.mosi_io_num = pins::kTftMosi;
        bus_cfg.miso_io_num = pins::kTftMiso;
        bus_cfg.sclk_io_num = pins::kTftSclk;
        bus_cfg.quadwp_io_num = -1;
        bus_cfg.quadhd_io_num = -1;
        bus_cfg.max_transfer_sz = kDmaBufPixels * sizeof(uint16_t);
        bus_cfg.intr_flags = 0;

        err = spi_bus_initialize(pins::kSpiHost, &bus_cfg, SPI_DMA_CH_AUTO);
        if (err != ESP_OK) {
            ESP_LOGE(kTag, "Echec init bus SPI%d: %s",
                     static_cast<int>(pins::kSpiHost), esp_err_to_name(err));
            return err;
        }
        s_spi_bus_initialized = true;
    }

    if (dma_buf_ == nullptr) {
        dma_buf_ = static_cast<uint16_t *>(
            heap_caps_malloc(kDmaBufPixels * sizeof(uint16_t), MALLOC_CAP_DMA));
        if (dma_buf_ == nullptr) {
            ESP_LOGE(kTag, "Echec allocation buffer DMA ST7796 (4096 o)");
            return ESP_ERR_NO_MEM;
        }
    }

    spi_device_interface_config_t dev_cfg = {};
    dev_cfg.clock_speed_hz = CONFIG_DSPROAMP_TFT_SPI_FREQ_HZ;
    dev_cfg.mode = 0;
    dev_cfg.flags = SPI_DEVICE_HALFDUPLEX | SPI_DEVICE_NO_DUMMY;
    dev_cfg.cs_ena_pretrans = 3;
    dev_cfg.cs_ena_posttrans = 2;
    dev_cfg.spics_io_num = pins::kTftCs;
    dev_cfg.queue_size = 7;
    dev_cfg.pre_cb = st7796_spi_pre_transfer_cb;

    err = spi_bus_add_device(pins::kSpiHost, &dev_cfg, &dev_handle_);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "Echec ajout peripherique ST7796 sur SPI: %s", esp_err_to_name(err));
        deinit();
        return err;
    }

    initialized_ = true;

    // Séquence d'initialisation complète ST7796 (issue de ST7796_Init.h + Rotation 3 BGR)
    vTaskDelay(pdMS_TO_TICKS(20));
    send_cmd(0x01);  // Software Reset
    vTaskDelay(pdMS_TO_TICKS(120));
    send_cmd(0x11);  // Sleep Out
    vTaskDelay(pdMS_TO_TICKS(120));

    static constexpr uint8_t kExt1On[] = {0xC3};
    static constexpr uint8_t kExt2On[] = {0x96};
    static constexpr uint8_t kMadctlInit[] = {0x48};
    static constexpr uint8_t kPixFmt[] = {0x55};
    static constexpr uint8_t kInvCtr[] = {0x01};
    static constexpr uint8_t kDfunc[] = {0x80, 0x02, 0x3B};
    static constexpr uint8_t kDoca[] = {0x40, 0x8A, 0x00, 0x00, 0x29, 0x19, 0xA5, 0x33};
    static constexpr uint8_t kPwr2[] = {0x06};
    static constexpr uint8_t kPwr3[] = {0xA7};
    static constexpr uint8_t kVcom[] = {0x18};
    static constexpr uint8_t kGammaPos[] = {
        0xF0, 0x09, 0x0B, 0x06, 0x04, 0x15, 0x2F,
        0x54, 0x42, 0x3C, 0x17, 0x14, 0x18, 0x1B};
    static constexpr uint8_t kGammaNeg[] = {
        0xE0, 0x09, 0x0B, 0x06, 0x04, 0x03, 0x2B,
        0x43, 0x42, 0x3B, 0x16, 0x14, 0x17, 0x1B};
    static constexpr uint8_t kExt1Off[] = {0x3C};
    static constexpr uint8_t kExt2Off[] = {0x69};
    static constexpr uint8_t kMadctlLandscapeRot3[] = {0xE8};  // MX | MY | MV | BGR -> 480x320

    send_cmd_data(0xF0, kExt1On, sizeof(kExt1On));
    send_cmd_data(0xF0, kExt2On, sizeof(kExt2On));
    send_cmd_data(0x36, kMadctlInit, sizeof(kMadctlInit));
    send_cmd_data(0x3A, kPixFmt, sizeof(kPixFmt));
    send_cmd_data(0xB4, kInvCtr, sizeof(kInvCtr));
    send_cmd_data(0xB6, kDfunc, sizeof(kDfunc));
    send_cmd_data(0xE8, kDoca, sizeof(kDoca));
    send_cmd_data(0xC1, kPwr2, sizeof(kPwr2));
    send_cmd_data(0xC2, kPwr3, sizeof(kPwr3));
    send_cmd_data(0xC5, kVcom, sizeof(kVcom));
    vTaskDelay(pdMS_TO_TICKS(20));

    send_cmd_data(0xE0, kGammaPos, sizeof(kGammaPos));
    send_cmd_data(0xE1, kGammaNeg, sizeof(kGammaNeg));
    vTaskDelay(pdMS_TO_TICKS(20));

    send_cmd_data(0xF0, kExt1Off, sizeof(kExt1Off));
    send_cmd_data(0xF0, kExt2Off, sizeof(kExt2Off));
    vTaskDelay(pdMS_TO_TICKS(20));

    send_cmd(0x29);  // Display ON
    vTaskDelay(pdMS_TO_TICKS(20));
    send_cmd_data(0x36, kMadctlLandscapeRot3, sizeof(kMadctlLandscapeRot3));

    fill_screen(0x0000);

    ESP_LOGI(kTag,
             "ST7796SPI+DMA initialise 480x320 (MOSI=%d, MISO=%d, SCLK=%d, CS=%d, DC=%d, %lu Hz, strip=%u o)",
             static_cast<int>(pins::kTftMosi), static_cast<int>(pins::kTftMiso),
             static_cast<int>(pins::kTftSclk), static_cast<int>(pins::kTftCs),
             static_cast<int>(pins::kTftDc),
             static_cast<unsigned long>(CONFIG_DSPROAMP_TFT_SPI_FREQ_HZ),
             static_cast<unsigned>(kDmaBufPixels * sizeof(uint16_t)));
    return ESP_OK;
}

esp_err_t St7796Spi::deinit() {
    if (dev_handle_ != nullptr) {
        spi_bus_remove_device(dev_handle_);
        dev_handle_ = nullptr;
    }
    if (dma_buf_ != nullptr) {
        heap_caps_free(dma_buf_);
        dma_buf_ = nullptr;
    }
    initialized_ = false;
    return ESP_OK;
}

esp_err_t St7796Spi::send_cmd_locked(uint8_t cmd, bool keep_cs_active) {
    spi_transaction_t t = {};
    t.length = 8;
    t.flags = SPI_TRANS_USE_TXDATA | (keep_cs_active ? SPI_TRANS_CS_KEEP_ACTIVE : 0U);
    t.tx_data[0] = cmd;
    t.user = reinterpret_cast<void *>(uintptr_t{0});
    esp_err_t err = spi_device_polling_transmit(dev_handle_, &t);
    dbg::record_spi_tx(1, false);
    dbg::record_spi_err("send_cmd", err, 1);
    return err;
}

esp_err_t St7796Spi::send_data_locked(const uint8_t *data, size_t len, bool keep_cs_active) {
    if (data == nullptr || len == 0) {
        return ESP_OK;
    }

    if (len <= 4) {
        spi_transaction_t t = {};
        t.length = len * 8;
        t.flags = SPI_TRANS_USE_TXDATA | (keep_cs_active ? SPI_TRANS_CS_KEEP_ACTIVE : 0U);
        std::memcpy(t.tx_data, data, len);
        t.user = reinterpret_cast<void *>(uintptr_t{1});
        esp_err_t err = spi_device_polling_transmit(dev_handle_, &t);
        dbg::record_spi_tx(len, false);
        dbg::record_spi_err("send_data_txdata", err, len);
        return err;
    }

    constexpr size_t kMaxChunkBytes = kDmaBufPixels * sizeof(uint16_t);
    if (esp_ptr_dma_capable(data) && (len <= kMaxChunkBytes)) {
        spi_transaction_t t = {};
        t.length = len * 8;
        t.tx_buffer = data;
        t.flags = keep_cs_active ? SPI_TRANS_CS_KEEP_ACTIVE : 0U;
        t.user = reinterpret_cast<void *>(uintptr_t{1});
        esp_err_t err = (len <= 512U) ? spi_device_polling_transmit(dev_handle_, &t)
                                      : spi_device_transmit(dev_handle_, &t);
        dbg::record_spi_tx(len, len > 512U);
        dbg::record_spi_err("send_data_direct", err, len);
        return err;
    }

    if (dma_buf_ == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    size_t offset = 0;
    while (offset < len) {
        const size_t chunk = std::min(kMaxChunkBytes, len - offset);
        const bool last_chunk = (offset + chunk >= len);
        const bool chunk_keep_cs = keep_cs_active || !last_chunk;
        std::memcpy(dma_buf_, data + offset, chunk);
        spi_transaction_t t = {};
        t.length = chunk * 8;
        t.tx_buffer = dma_buf_;
        t.flags = chunk_keep_cs ? SPI_TRANS_CS_KEEP_ACTIVE : 0U;
        t.user = reinterpret_cast<void *>(uintptr_t{1});
        esp_err_t err = (chunk <= 512U) ? spi_device_polling_transmit(dev_handle_, &t)
                                        : spi_device_transmit(dev_handle_, &t);
        dbg::record_spi_tx(chunk, chunk > 512U);
        dbg::record_spi_err("send_data_chunk", err, chunk);
        if (err != ESP_OK) {
            return err;
        }
        offset += chunk;
    }
    return ESP_OK;
}

esp_err_t St7796Spi::send_cmd_data_locked(uint8_t cmd, const uint8_t *data, size_t len) {
    const bool has_data = (data != nullptr && len > 0);
    esp_err_t err = send_cmd_locked(cmd, has_data);
    if (err != ESP_OK || !has_data) {
        return err;
    }
    return send_data_locked(data, len, false);
}

void St7796Spi::set_addr_window_and_ramwr_locked(int16_t x0, int16_t y0, int16_t x1, int16_t y1) {
    if (x0 < 0 || y0 < 0 || x1 < x0 || y1 < y0 || x1 >= kWidth || y1 >= kHeight) {
        dbg::record_bad_window(x0, y0, x1, y1);
        x0 = std::clamp<int16_t>(x0, 0, kWidth - 1);
        x1 = std::clamp<int16_t>(x1, x0, kWidth - 1);
        y0 = std::clamp<int16_t>(y0, 0, kHeight - 1);
        y1 = std::clamp<int16_t>(y1, y0, kHeight - 1);
    }
    const uint8_t caset[4] = {
        static_cast<uint8_t>((x0 >> 8) & 0xFF),
        static_cast<uint8_t>(x0 & 0xFF),
        static_cast<uint8_t>((x1 >> 8) & 0xFF),
        static_cast<uint8_t>(x1 & 0xFF),
    };
    const uint8_t paset[4] = {
        static_cast<uint8_t>((y0 >> 8) & 0xFF),
        static_cast<uint8_t>(y0 & 0xFF),
        static_cast<uint8_t>((y1 >> 8) & 0xFF),
        static_cast<uint8_t>(y1 & 0xFF),
    };
    (void)send_cmd_data_locked(0x2A, caset, sizeof(caset));
    (void)send_cmd_data_locked(0x2B, paset, sizeof(paset));
    (void)send_cmd_locked(0x2C, true);
}

esp_err_t St7796Spi::send_cmd(uint8_t cmd) {
    if (!initialized_ || dev_handle_ == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t err = spi_device_acquire_bus(dev_handle_, portMAX_DELAY);
    if (err != ESP_OK) {
        dbg::record_spi_err("send_cmd_acq", err, 1);
        return err;
    }
    err = send_cmd_locked(cmd, false);
    spi_device_release_bus(dev_handle_);
    return err;
}

esp_err_t St7796Spi::send_data(const uint8_t *data, size_t len) {
    if (!initialized_ || dev_handle_ == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    if (data == nullptr || len == 0) {
        return ESP_OK;
    }
    esp_err_t err = spi_device_acquire_bus(dev_handle_, portMAX_DELAY);
    if (err != ESP_OK) {
        dbg::record_spi_err("send_data_acq", err, len);
        return err;
    }
    err = send_data_locked(data, len, false);
    spi_device_release_bus(dev_handle_);
    return err;
}

esp_err_t St7796Spi::send_cmd_data(uint8_t cmd, const uint8_t *data, size_t len) {
    if (!initialized_ || dev_handle_ == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t err = spi_device_acquire_bus(dev_handle_, portMAX_DELAY);
    if (err != ESP_OK) {
        dbg::record_spi_err("send_cmd_data_acq", err, len);
        return err;
    }
    err = send_cmd_data_locked(cmd, data, len);
    spi_device_release_bus(dev_handle_);
    return err;
}

void St7796Spi::refresh_guard_registers() {
    if (!initialized_ || dev_handle_ == nullptr) {
        return;
    }
    if (spi_device_acquire_bus(dev_handle_, portMAX_DELAY) != ESP_OK) {
        return;
    }
    static constexpr uint8_t kPixFmt[] = {0x55};
    static constexpr uint8_t kMadctlLandscapeRot3[] = {0xE8};
    (void)send_cmd_data_locked(0x3A, kPixFmt, sizeof(kPixFmt));
    (void)send_cmd_data_locked(0x36, kMadctlLandscapeRot3, sizeof(kMadctlLandscapeRot3));
    (void)send_cmd_locked(0x20, false);  // Display Inversion OFF
    (void)send_cmd_locked(0x13, false);  // Normal Display Mode ON
    (void)send_cmd_locked(0x29, false);  // Display ON
    spi_device_release_bus(dev_handle_);
    dbg::record_guard_refresh();
}

void St7796Spi::set_addr_window(int16_t x0, int16_t y0, int16_t x1, int16_t y1) {
    if (!initialized_ || dev_handle_ == nullptr) {
        return;
    }
    if (spi_device_acquire_bus(dev_handle_, portMAX_DELAY) != ESP_OK) {
        return;
    }
    if (x0 < 0 || y0 < 0 || x1 < x0 || y1 < y0 || x1 >= kWidth || y1 >= kHeight) {
        dbg::record_bad_window(x0, y0, x1, y1);
    }
    const uint8_t caset[4] = {
        static_cast<uint8_t>((x0 >> 8) & 0xFF),
        static_cast<uint8_t>(x0 & 0xFF),
        static_cast<uint8_t>((x1 >> 8) & 0xFF),
        static_cast<uint8_t>(x1 & 0xFF),
    };
    const uint8_t paset[4] = {
        static_cast<uint8_t>((y0 >> 8) & 0xFF),
        static_cast<uint8_t>(y0 & 0xFF),
        static_cast<uint8_t>((y1 >> 8) & 0xFF),
        static_cast<uint8_t>(y1 & 0xFF),
    };
    (void)send_cmd_data_locked(0x2A, caset, sizeof(caset));
    (void)send_cmd_data_locked(0x2B, paset, sizeof(paset));
    (void)send_cmd_locked(0x2C, false);
    spi_device_release_bus(dev_handle_);
}

void St7796Spi::push_color_repeat(uint16_t color, uint32_t count) {
    if (!initialized_ || dev_handle_ == nullptr || count == 0 || dma_buf_ == nullptr) {
        return;
    }
    if (spi_device_acquire_bus(dev_handle_, portMAX_DELAY) != ESP_OK) {
        return;
    }
    (void)push_color_repeat_locked(dev_handle_, dma_buf_, color, count);
    spi_device_release_bus(dev_handle_);
}

void St7796Spi::push_pixels_be(const uint16_t *pixels_be, uint32_t count) {
    if (!initialized_ || dev_handle_ == nullptr || pixels_be == nullptr || count == 0) {
        return;
    }
    if (spi_device_acquire_bus(dev_handle_, portMAX_DELAY) != ESP_OK) {
        return;
    }
    (void)send_data_locked(reinterpret_cast<const uint8_t *>(pixels_be),
                           count * sizeof(uint16_t), false);
    spi_device_release_bus(dev_handle_);
}

void St7796Spi::fill_screen(uint16_t color) {
    fill_rect(0, 0, kWidth, kHeight, color);
}

void St7796Spi::fill_rect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color) {
    if (!initialized_ || dev_handle_ == nullptr || dma_buf_ == nullptr || w <= 0 || h <= 0) {
        return;
    }
    int32_t x0 = x;
    int32_t y0 = y;
    int32_t x1 = static_cast<int32_t>(x) + w - 1;
    int32_t y1 = static_cast<int32_t>(y) + h - 1;

    if (x1 < 0 || y1 < 0 || x0 >= kWidth || y0 >= kHeight) {
        return;
    }
    x0 = std::max<int32_t>(x0, 0);
    y0 = std::max<int32_t>(y0, 0);
    x1 = std::min<int32_t>(x1, kWidth - 1);
    y1 = std::min<int32_t>(y1, kHeight - 1);

    const uint32_t count = static_cast<uint32_t>((x1 - x0 + 1) * (y1 - y0 + 1));
    if (spi_device_acquire_bus(dev_handle_, portMAX_DELAY) != ESP_OK) {
        return;
    }
    set_addr_window_and_ramwr_locked(static_cast<int16_t>(x0), static_cast<int16_t>(y0),
                                     static_cast<int16_t>(x1), static_cast<int16_t>(y1));
    (void)push_color_repeat_locked(dev_handle_, dma_buf_, color, count);
    spi_device_release_bus(dev_handle_);
}

void St7796Spi::draw_pixel(int16_t x, int16_t y, uint16_t color) {
    if (!initialized_ || dev_handle_ == nullptr) {
        return;
    }
    if (x < 0 || y < 0 || x >= kWidth || y >= kHeight) {
        dbg::record_bad_window(x, y, x, y);
        return;
    }
    if (spi_device_acquire_bus(dev_handle_, portMAX_DELAY) != ESP_OK) {
        return;
    }
    set_addr_window_and_ramwr_locked(x, y, x, y);
    const uint8_t px[2] = {
        static_cast<uint8_t>((color >> 8) & 0xFF),
        static_cast<uint8_t>(color & 0xFF),
    };
    (void)send_data_locked(px, sizeof(px), false);
    spi_device_release_bus(dev_handle_);
}

void St7796Spi::draw_fast_hline(int16_t x, int16_t y, int16_t w, uint16_t color) {
    fill_rect(x, y, w, 1, color);
}

void St7796Spi::draw_fast_vline(int16_t x, int16_t y, int16_t h, uint16_t color) {
    fill_rect(x, y, 1, h, color);
}

void St7796Spi::draw_line(int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint16_t color) {
    if (x0 == x1) {
        if (y0 > y1) {
            std::swap(y0, y1);
        }
        draw_fast_vline(x0, y0, static_cast<int16_t>(y1 - y0 + 1), color);
        return;
    }
    if (y0 == y1) {
        if (x0 > x1) {
            std::swap(x0, x1);
        }
        draw_fast_hline(x0, y0, static_cast<int16_t>(x1 - x0 + 1), color);
        return;
    }

    const bool steep = std::abs(y1 - y0) > std::abs(x1 - x0);
    if (steep) {
        std::swap(x0, y0);
        std::swap(x1, y1);
    }
    if (x0 > x1) {
        std::swap(x0, x1);
        std::swap(y0, y1);
    }

    const int16_t dx = x1 - x0;
    const int16_t dy = static_cast<int16_t>(std::abs(y1 - y0));
    int16_t err = dx / 2;
    const int16_t ystep = (y0 < y1) ? 1 : -1;

    for (; x0 <= x1; ++x0) {
        if (steep) {
            draw_pixel(y0, x0, color);
        } else {
            draw_pixel(x0, y0, color);
        }
        err = static_cast<int16_t>(err - dy);
        if (err < 0) {
            y0 = static_cast<int16_t>(y0 + ystep);
            err = static_cast<int16_t>(err + dx);
        }
    }
}

void St7796Spi::draw_rect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color) {
    if (w <= 0 || h <= 0) {
        return;
    }
    draw_fast_hline(x, y, w, color);
    draw_fast_hline(x, static_cast<int16_t>(y + h - 1), w, color);
    draw_fast_vline(x, y, h, color);
    draw_fast_vline(static_cast<int16_t>(x + w - 1), y, h, color);
}

void St7796Spi::draw_circle_helper(int16_t cx, int16_t cy, int16_t r,
                                   uint8_t cornername, uint16_t color) {
    int16_t f = static_cast<int16_t>(1 - r);
    int16_t ddF_x = 1;
    int16_t ddF_y = static_cast<int16_t>(-2 * r);
    int16_t x = 0;
    int16_t y = r;

    while (x < y) {
        if (f >= 0) {
            --y;
            ddF_y = static_cast<int16_t>(ddF_y + 2);
            f = static_cast<int16_t>(f + ddF_y);
        }
        ++x;
        ddF_x = static_cast<int16_t>(ddF_x + 2);
        f = static_cast<int16_t>(f + ddF_x);
        if (cornername & 0x04U) {
            draw_pixel(cx + x, cy + y, color);
            draw_pixel(cx + y, cy + x, color);
        }
        if (cornername & 0x02U) {
            draw_pixel(cx + x, cy - y, color);
            draw_pixel(cx + y, cy - x, color);
        }
        if (cornername & 0x08U) {
            draw_pixel(cx - y, cy + x, color);
            draw_pixel(cx - x, cy + y, color);
        }
        if (cornername & 0x01U) {
            draw_pixel(cx - y, cy - x, color);
            draw_pixel(cx - x, cy - y, color);
        }
    }
}

void St7796Spi::fill_circle_helper(int16_t cx, int16_t cy, int16_t r,
                                   uint8_t cornername, int16_t delta, uint16_t color) {
    int16_t f = static_cast<int16_t>(1 - r);
    int16_t ddF_x = 1;
    int16_t ddF_y = static_cast<int16_t>(-2 * r);
    int16_t x = 0;
    int16_t y = r;

    while (x < y) {
        if (f >= 0) {
            --y;
            ddF_y = static_cast<int16_t>(ddF_y + 2);
            f = static_cast<int16_t>(f + ddF_y);
        }
        ++x;
        ddF_x = static_cast<int16_t>(ddF_x + 2);
        f = static_cast<int16_t>(f + ddF_x);

        if (cornername & 0x01U) {
            draw_fast_vline(cx + x, cy - y, static_cast<int16_t>(2 * y + 1 + delta), color);
            draw_fast_vline(cx + y, cy - x, static_cast<int16_t>(2 * x + 1 + delta), color);
        }
        if (cornername & 0x02U) {
            draw_fast_vline(cx - x, cy - y, static_cast<int16_t>(2 * y + 1 + delta), color);
            draw_fast_vline(cx - y, cy - x, static_cast<int16_t>(2 * x + 1 + delta), color);
        }
    }
}

void St7796Spi::draw_circle(int16_t cx, int16_t cy, int16_t r, uint16_t color) {
    if (r < 0) {
        return;
    }
    int16_t f = static_cast<int16_t>(1 - r);
    int16_t ddF_x = 1;
    int16_t ddF_y = static_cast<int16_t>(-2 * r);
    int16_t x = 0;
    int16_t y = r;

    draw_pixel(cx, cy + r, color);
    draw_pixel(cx, cy - r, color);
    draw_pixel(cx + r, cy, color);
    draw_pixel(cx - r, cy, color);

    while (x < y) {
        if (f >= 0) {
            --y;
            ddF_y = static_cast<int16_t>(ddF_y + 2);
            f = static_cast<int16_t>(f + ddF_y);
        }
        ++x;
        ddF_x = static_cast<int16_t>(ddF_x + 2);
        f = static_cast<int16_t>(f + ddF_x);

        draw_pixel(cx + x, cy + y, color);
        draw_pixel(cx - x, cy + y, color);
        draw_pixel(cx + x, cy - y, color);
        draw_pixel(cx - x, cy - y, color);
        draw_pixel(cx + y, cy + x, color);
        draw_pixel(cx - y, cy + x, color);
        draw_pixel(cx + y, cy - x, color);
        draw_pixel(cx - y, cy - x, color);
    }
}

void St7796Spi::fill_circle(int16_t cx, int16_t cy, int16_t r, uint16_t color) {
    if (r < 0) {
        return;
    }
    draw_fast_vline(cx, static_cast<int16_t>(cy - r), static_cast<int16_t>(2 * r + 1), color);
    fill_circle_helper(cx, cy, r, 3, 0, color);
}

void St7796Spi::draw_round_rect(int16_t x, int16_t y, int16_t w, int16_t h,
                                int16_t r, uint16_t color) {
    if (w <= 0 || h <= 0) {
        return;
    }
    const int16_t max_r = std::min(w, h) / 2;
    r = std::clamp<int16_t>(r, 0, max_r);

    draw_fast_hline(x + r, y, w - 2 * r, color);
    draw_fast_hline(x + r, y + h - 1, w - 2 * r, color);
    draw_fast_vline(x, y + r, h - 2 * r, color);
    draw_fast_vline(x + w - 1, y + r, h - 2 * r, color);

    if (r > 0) {
        draw_circle_helper(x + r, y + r, r, 1, color);
        draw_circle_helper(x + w - r - 1, y + r, r, 2, color);
        draw_circle_helper(x + w - r - 1, y + h - r - 1, r, 4, color);
        draw_circle_helper(x + r, y + h - r - 1, r, 8, color);
    }
}

void St7796Spi::fill_round_rect(int16_t x, int16_t y, int16_t w, int16_t h,
                                int16_t r, uint16_t color) {
    if (w <= 0 || h <= 0) {
        return;
    }
    const int16_t max_r = std::min(w, h) / 2;
    r = std::clamp<int16_t>(r, 0, max_r);

    fill_rect(x + r, y, w - 2 * r, h, color);
    if (r > 0) {
        fill_circle_helper(x + w - r - 1, y + r, r, 1, h - 2 * r - 1, color);
        fill_circle_helper(x + r, y + r, r, 2, h - 2 * r - 1, color);
    }
}

void St7796Spi::fill_triangle(int16_t x0, int16_t y0, int16_t x1, int16_t y1,
                              int16_t x2, int16_t y2, uint16_t color) {
    if (y0 > y1) {
        std::swap(y0, y1);
        std::swap(x0, x1);
    }
    if (y1 > y2) {
        std::swap(y2, y1);
        std::swap(x2, x1);
    }
    if (y0 > y1) {
        std::swap(y0, y1);
        std::swap(x0, x1);
    }

    if (y0 == y2) {
        int16_t a = x0;
        int16_t b = x0;
        if (x1 < a) a = x1;
        else if (x1 > b) b = x1;
        if (x2 < a) a = x2;
        else if (x2 > b) b = x2;
        draw_fast_hline(a, y0, static_cast<int16_t>(b - a + 1), color);
        return;
    }

    const int32_t dx01 = x1 - x0;
    const int32_t dy01 = y1 - y0;
    const int32_t dx02 = x2 - x0;
    const int32_t dy02 = y2 - y0;
    const int32_t dx12 = x2 - x1;
    const int32_t dy12 = y2 - y1;
    int32_t sa = 0;
    int32_t sb = 0;

    const int16_t last = (y1 == y2) ? y1 : static_cast<int16_t>(y1 - 1);
    int16_t y = y0;
    for (; y <= last; ++y) {
        int32_t a = x0 + sa / dy01;
        int32_t b = x0 + sb / dy02;
        sa += dx01;
        sb += dx02;
        if (a > b) {
            std::swap(a, b);
        }
        draw_fast_hline(static_cast<int16_t>(a), y, static_cast<int16_t>(b - a + 1), color);
    }

    sa = dx12 * (y - y1);
    sb = dx02 * (y - y0);
    for (; y <= y2; ++y) {
        int32_t a = x1 + sa / dy12;
        int32_t b = x0 + sb / dy02;
        sa += dx12;
        sb += dx02;
        if (a > b) {
            std::swap(a, b);
        }
        draw_fast_hline(static_cast<int16_t>(a), y, static_cast<int16_t>(b - a + 1), color);
    }
}

void St7796Spi::draw_arc_gauge(int16_t cx, int16_t cy, int16_t inner_r, int16_t outer_r,
                               int16_t start_deg, int16_t end_deg, float active_end_deg,
                               uint16_t active_color, uint16_t inactive_color,
                               uint16_t bg_color, int16_t center_disk_r,
                               uint16_t center_disk_color,
                               int16_t clip_x0, int16_t clip_y0,
                               int16_t clip_x1, int16_t clip_y1) {
    if (!initialized_ || dev_handle_ == nullptr || dma_buf_ == nullptr ||
        outer_r <= 0 || inner_r < 0 || inner_r >= outer_r || end_deg <= start_deg) {
        return;
    }

    int16_t x0 = std::clamp<int16_t>(static_cast<int16_t>(cx - outer_r - 2), 0, kWidth - 1);
    int16_t y0 = std::clamp<int16_t>(static_cast<int16_t>(cy - outer_r - 2), 0, kHeight - 1);
    int16_t x1 = std::clamp<int16_t>(static_cast<int16_t>(cx + outer_r + 2), 0, kWidth - 1);
    int16_t y1 = std::clamp<int16_t>(static_cast<int16_t>(cy + outer_r + 2), 0, kHeight - 1);
    if (clip_x0 >= 0 && clip_y0 >= 0 && clip_x1 >= clip_x0 && clip_y1 >= clip_y0) {
        x0 = std::max(x0, clip_x0);
        y0 = std::max(y0, clip_y0);
        x1 = std::min(x1, clip_x1);
        y1 = std::min(y1, clip_y1);
    }
    const int16_t w = static_cast<int16_t>(x1 - x0 + 1);
    if (w <= 0 || y1 < y0) {
        return;
    }

    const uint16_t active_be = swap_rgb565(active_color);
    const uint16_t inactive_be = swap_rgb565(inactive_color);
    const uint16_t bg_be = swap_rgb565(bg_color);
    const uint16_t disk_be = swap_rgb565(center_disk_color);

    const int32_t outer_r2 = static_cast<int32_t>(outer_r) * outer_r;
    const int32_t inner_r2 = static_cast<int32_t>(inner_r) * inner_r;
    const int32_t disk_r2 =
        (center_disk_r > 0) ? (static_cast<int32_t>(center_disk_r) * center_disk_r) : -1;

    constexpr float kRadToDeg = 180.0f / 3.14159265f;
    const float start_f = static_cast<float>(start_deg);
    const float span_deg = static_cast<float>(end_deg - start_deg);
    const float active_span = std::clamp(active_end_deg - start_f, 0.0f, span_deg);
    const bool standard_bottom_gap = (start_deg == 135 && end_deg == 405);

    const int16_t rows_per_chunk =
        std::max<int16_t>(1, static_cast<int16_t>(kDmaBufPixels / static_cast<size_t>(w)));

    if (spi_device_acquire_bus(dev_handle_, portMAX_DELAY) != ESP_OK) {
        return;
    }
    set_addr_window_and_ramwr_locked(x0, y0, x1, y1);

    for (int16_t y = y0; y <= y1; y = static_cast<int16_t>(y + rows_per_chunk)) {
        const int16_t chunk_rows =
            std::min<int16_t>(rows_per_chunk, static_cast<int16_t>(y1 - y + 1));
        uint16_t *dst = dma_buf_;

        for (int16_t r = 0; r < chunk_rows; ++r) {
            const int32_t dy = static_cast<int32_t>(y + r) - cy;
            const int32_t dy2 = dy * dy;
            for (int16_t x = x0; x <= x1; ++x) {
                const int32_t dx = static_cast<int32_t>(x) - cx;
                const int32_t r2 = dx * dx + dy2;
                uint16_t px = bg_be;
                if (r2 <= disk_r2) {
                    px = disk_be;
                } else if (r2 >= inner_r2 && r2 <= outer_r2) {
                    if (!(standard_bottom_gap && dy > 0 && std::abs(dx) < dy)) {
                        float rel = std::atan2(static_cast<float>(dy), static_cast<float>(dx)) *
                                        kRadToDeg -
                                    start_f;
                        if (rel < 0.0f) {
                            rel += 360.0f;
                        }
                        if (rel >= 360.0f) {
                            rel -= 360.0f;
                        }
                        if (rel <= span_deg) {
                            px = (rel <= active_span) ? active_be : inactive_be;
                        }
                    }
                }
                *dst++ = px;
            }
        }

        const bool keep_cs = (y + chunk_rows) <= y1;
        const size_t chunk_bytes =
            static_cast<size_t>(chunk_rows) * static_cast<size_t>(w) * sizeof(uint16_t);
        if (send_data_locked(reinterpret_cast<const uint8_t *>(dma_buf_), chunk_bytes, keep_cs) !=
            ESP_OK) {
            break;
        }
    }

    spi_device_release_bus(dev_handle_);
}

int16_t St7796Spi::text_width(const char *str, uint8_t size) {
    if (str == nullptr || size == 0) {
        return 0;
    }
    char clean[96];
    const size_t n = utf8_to_ascii(str, clean, sizeof(clean));
    return static_cast<int16_t>(n * 6U * size);
}

void St7796Spi::draw_text(const char *str, int16_t x, int16_t y, uint8_t size,
                          uint16_t fg, uint16_t bg, TextDatum datum) {
    if (!initialized_ || str == nullptr || size == 0 || dma_buf_ == nullptr) {
        return;
    }
    char clean[96];
    const size_t len = utf8_to_ascii(str, clean, sizeof(clean));
    if (len == 0) {
        return;
    }

    const int16_t total_w = static_cast<int16_t>(len * 6U * size);
    const int16_t total_h = static_cast<int16_t>(8U * size);

    int16_t dx = x;
    int16_t dy = y;
    switch (datum) {
        case TextDatum::TopLeft:
            break;
        case TextDatum::TopCenter:
            dx = static_cast<int16_t>(x - total_w / 2);
            break;
        case TextDatum::TopRight:
            dx = static_cast<int16_t>(x - total_w);
            break;
        case TextDatum::MiddleLeft:
            dy = static_cast<int16_t>(y - total_h / 2);
            break;
        case TextDatum::MiddleCenter:
            dx = static_cast<int16_t>(x - total_w / 2);
            dy = static_cast<int16_t>(y - total_h / 2);
            break;
        case TextDatum::MiddleRight:
            dx = static_cast<int16_t>(x - total_w);
            dy = static_cast<int16_t>(y - total_h / 2);
            break;
    }

    const uint16_t fg_be = swap_rgb565(fg);
    const uint16_t bg_be = swap_rgb565(bg);
    const int16_t cell_w = static_cast<int16_t>(6U * size);
    const int16_t cell_h = static_cast<int16_t>(8U * size);
    const size_t cell_pixels = static_cast<size_t>(cell_w) * static_cast<size_t>(cell_h);
    const bool fast_cell_dma = (fg != bg) && (cell_pixels <= kDmaBufPixels);
    const size_t max_chars_per_buf =
        fast_cell_dma ? std::max<size_t>(1, kDmaBufPixels / cell_pixels) : 0U;

    size_t idx = 0;
    while (idx < len) {
        const int16_t cx0 = static_cast<int16_t>(dx + static_cast<int16_t>(idx) * cell_w);
        if (fast_cell_dma && dev_handle_ != nullptr && dy >= 0 && (dy + cell_h) <= kHeight &&
            cx0 >= 0 && (cx0 + cell_w) <= kWidth) {
            size_t batch_n = 1;
            while ((idx + batch_n) < len && batch_n < max_chars_per_buf) {
                const int16_t next_x_end =
                    static_cast<int16_t>(dx + static_cast<int16_t>(idx + batch_n + 1U) * cell_w);
                if (next_x_end > kWidth) {
                    break;
                }
                ++batch_n;
            }
            const int16_t batch_w = static_cast<int16_t>(batch_n * static_cast<size_t>(cell_w));
            for (size_t c = 0; c < batch_n; ++c) {
                const uint8_t *glyph = glyph_for(static_cast<uint8_t>(clean[idx + c]));
                const int16_t base_col = static_cast<int16_t>(c * static_cast<size_t>(cell_w));
                for (int16_t row = 0; row < 8; ++row) {
                    for (int16_t sy = 0; sy < size; ++sy) {
                        const int16_t py = static_cast<int16_t>(row * size + sy);
                        uint16_t *dst_row = &dma_buf_[py * batch_w + base_col];
                        for (int16_t col = 0; col < 6; ++col) {
                            const bool lit = (col < 5) && (((glyph[col] >> row) & 0x01U) != 0U);
                            const uint16_t px_be = lit ? fg_be : bg_be;
                            for (int16_t sx = 0; sx < size; ++sx) {
                                dst_row[col * size + sx] = px_be;
                            }
                        }
                    }
                }
            }
            if (spi_device_acquire_bus(dev_handle_, portMAX_DELAY) == ESP_OK) {
                set_addr_window_and_ramwr_locked(cx0, dy, static_cast<int16_t>(cx0 + batch_w - 1),
                                                 static_cast<int16_t>(dy + cell_h - 1));
                (void)send_data_locked(
                    reinterpret_cast<const uint8_t *>(dma_buf_),
                    static_cast<size_t>(batch_w) * static_cast<size_t>(cell_h) * sizeof(uint16_t),
                    false);
                spi_device_release_bus(dev_handle_);
            }
            idx += batch_n;
        } else {
            const uint8_t *glyph = glyph_for(static_cast<uint8_t>(clean[idx]));
            for (int16_t col = 0; col < 6; ++col) {
                const uint8_t line = (col < 5) ? glyph[col] : 0U;
                for (int16_t row = 0; row < 8; ++row) {
                    const bool lit = ((line >> row) & 0x01U) != 0U;
                    if (lit || fg != bg) {
                        const uint16_t c = lit ? fg : bg;
                        if (size == 1) {
                            draw_pixel(cx0 + col, dy + row, c);
                        } else {
                            fill_rect(cx0 + col * size, dy + row * size, size, size, c);
                        }
                    }
                }
            }
            ++idx;
        }
    }
}

#else  // CONFIG_DSPROAMP_HW_LCD_2X16

St7796Spi::~St7796Spi() = default;
esp_err_t St7796Spi::init() { return ESP_OK; }
esp_err_t St7796Spi::deinit() { return ESP_OK; }
esp_err_t St7796Spi::send_cmd(uint8_t cmd) { (void)cmd; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t St7796Spi::send_data(const uint8_t *data, size_t len) { (void)data; (void)len; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t St7796Spi::send_cmd_data(uint8_t cmd, const uint8_t *data, size_t len) {
    (void)cmd; (void)data; (void)len; return ESP_ERR_NOT_SUPPORTED;
}
void St7796Spi::refresh_guard_registers() {}
esp_err_t St7796Spi::send_cmd_locked(uint8_t cmd, bool keep_cs_active) {
    (void)cmd; (void)keep_cs_active; return ESP_ERR_NOT_SUPPORTED;
}
esp_err_t St7796Spi::send_data_locked(const uint8_t *data, size_t len, bool keep_cs_active) {
    (void)data; (void)len; (void)keep_cs_active; return ESP_ERR_NOT_SUPPORTED;
}
esp_err_t St7796Spi::send_cmd_data_locked(uint8_t cmd, const uint8_t *data, size_t len) {
    (void)cmd; (void)data; (void)len; return ESP_ERR_NOT_SUPPORTED;
}
void St7796Spi::set_addr_window_and_ramwr_locked(int16_t x0, int16_t y0, int16_t x1, int16_t y1) {
    (void)x0; (void)y0; (void)x1; (void)y1;
}
void St7796Spi::set_addr_window(int16_t x0, int16_t y0, int16_t x1, int16_t y1) {
    (void)x0; (void)y0; (void)x1; (void)y1;
}
void St7796Spi::push_color_repeat(uint16_t color, uint32_t count) { (void)color; (void)count; }
void St7796Spi::push_pixels_be(const uint16_t *pixels_be, uint32_t count) { (void)pixels_be; (void)count; }
void St7796Spi::fill_screen(uint16_t color) { (void)color; }
void St7796Spi::fill_rect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color) {
    (void)x; (void)y; (void)w; (void)h; (void)color;
}
void St7796Spi::draw_pixel(int16_t x, int16_t y, uint16_t color) { (void)x; (void)y; (void)color; }
void St7796Spi::draw_fast_hline(int16_t x, int16_t y, int16_t w, uint16_t color) {
    (void)x; (void)y; (void)w; (void)color;
}
void St7796Spi::draw_fast_vline(int16_t x, int16_t y, int16_t h, uint16_t color) {
    (void)x; (void)y; (void)h; (void)color;
}
void St7796Spi::draw_line(int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint16_t color) {
    (void)x0; (void)y0; (void)x1; (void)y1; (void)color;
}
void St7796Spi::draw_rect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color) {
    (void)x; (void)y; (void)w; (void)h; (void)color;
}
void St7796Spi::draw_circle(int16_t cx, int16_t cy, int16_t r, uint16_t color) {
    (void)cx; (void)cy; (void)r; (void)color;
}
void St7796Spi::fill_circle(int16_t cx, int16_t cy, int16_t r, uint16_t color) {
    (void)cx; (void)cy; (void)r; (void)color;
}
void St7796Spi::draw_round_rect(int16_t x, int16_t y, int16_t w, int16_t h, int16_t r, uint16_t color) {
    (void)x; (void)y; (void)w; (void)h; (void)r; (void)color;
}
void St7796Spi::fill_round_rect(int16_t x, int16_t y, int16_t w, int16_t h, int16_t r, uint16_t color) {
    (void)x; (void)y; (void)w; (void)h; (void)r; (void)color;
}
void St7796Spi::fill_triangle(int16_t x0, int16_t y0, int16_t x1, int16_t y1,
                              int16_t x2, int16_t y2, uint16_t color) {
    (void)x0; (void)y0; (void)x1; (void)y1; (void)x2; (void)y2; (void)color;
}
void St7796Spi::draw_arc_gauge(int16_t cx, int16_t cy, int16_t inner_r, int16_t outer_r,
                               int16_t start_deg, int16_t end_deg, float active_end_deg,
                               uint16_t active_color, uint16_t inactive_color,
                               uint16_t bg_color, int16_t center_disk_r,
                               uint16_t center_disk_color,
                               int16_t clip_x0, int16_t clip_y0,
                               int16_t clip_x1, int16_t clip_y1) {
    (void)cx; (void)cy; (void)inner_r; (void)outer_r; (void)start_deg; (void)end_deg;
    (void)active_end_deg; (void)active_color; (void)inactive_color; (void)bg_color;
    (void)center_disk_r; (void)center_disk_color;
    (void)clip_x0; (void)clip_y0; (void)clip_x1; (void)clip_y1;
}
void St7796Spi::draw_text(const char *str, int16_t x, int16_t y, uint8_t size,
                          uint16_t fg, uint16_t bg, TextDatum datum) {
    (void)str; (void)x; (void)y; (void)size; (void)fg; (void)bg; (void)datum;
}
int16_t St7796Spi::text_width(const char *str, uint8_t size) { (void)str; (void)size; return 0; }

#endif

}  // namespace dsproamp::ui
