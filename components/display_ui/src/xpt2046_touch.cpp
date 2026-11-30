#include "display_ui.hpp"

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include "board_pins.hpp"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ui_debug.hpp"

namespace dsproamp::ui {

namespace {
constexpr const char *kTag = "xpt2046_touch";
constexpr int32_t kRawDeadband = 25;
}  // namespace

#if defined(CONFIG_DSPROAMP_HW_TFT_TOUCH)

Xpt2046Touch::~Xpt2046Touch() {
    deinit();
}

esp_err_t Xpt2046Touch::init() {
    if (initialized_) {
        return ESP_OK;
    }

    spi_device_interface_config_t dev_cfg = {};
    dev_cfg.clock_speed_hz = CONFIG_DSPROAMP_TOUCH_SPI_FREQ_HZ;
    dev_cfg.mode = 0;
    dev_cfg.spics_io_num = pins::kTouchCs;
    dev_cfg.queue_size = 2;

    esp_err_t err = spi_bus_add_device(pins::kSpiHost, &dev_cfg, &dev_handle_);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "Echec ajout peripherique XPT2046 sur SPI: %s", esp_err_to_name(err));
        return err;
    }

    initialized_ = true;
    ESP_LOGI(kTag, "Tactile XPT2046 initialise (CS=%d, %lu Hz)",
             static_cast<int>(pins::kTouchCs),
             static_cast<unsigned long>(CONFIG_DSPROAMP_TOUCH_SPI_FREQ_HZ));
    return ESP_OK;
}

esp_err_t Xpt2046Touch::deinit() {
    if (dev_handle_ != nullptr) {
        spi_bus_remove_device(dev_handle_);
        dev_handle_ = nullptr;
    }
    initialized_ = false;
    return ESP_OK;
}

void Xpt2046Touch::set_calibration(const uint16_t cal[5]) {
    if (cal != nullptr && is_calibration_valid(cal)) {
        taskENTER_CRITICAL(&cal_lock_);
        std::memcpy(cal_data_, cal, sizeof(cal_data_));
        if (cal_data_[0] == 0) cal_data_[0] = 1;
        if (cal_data_[1] == 0) cal_data_[1] = 1;
        if (cal_data_[2] == 0) cal_data_[2] = 1;
        if (cal_data_[3] == 0) cal_data_[3] = 1;
        taskEXIT_CRITICAL(&cal_lock_);
    }
}

void Xpt2046Touch::get_calibration(uint16_t out_cal[5]) const {
    if (out_cal != nullptr) {
        taskENTER_CRITICAL(&cal_lock_);
        std::memcpy(out_cal, cal_data_, sizeof(cal_data_));
        taskEXIT_CRITICAL(&cal_lock_);
    }
}

bool Xpt2046Touch::is_calibration_valid(const uint16_t cal[5]) {
    if (cal == nullptr) {
        return false;
    }
    if (cal[0] < 100 || cal[0] > 700 || cal[2] < 100 || cal[2] > 700) {
        return false;
    }
    if (cal[1] < 3000 || cal[1] > 4000 || cal[3] < 3000 || cal[3] > 4000) {
        return false;
    }
    return true;
}

uint16_t Xpt2046Touch::read_channel(uint8_t cmd) {
    if (!initialized_ || dev_handle_ == nullptr) {
        return 0;
    }
    spi_transaction_t t = {};
    t.length = 24;
    t.flags = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA;
    t.tx_data[0] = cmd;
    t.tx_data[1] = 0x00;
    t.tx_data[2] = 0x00;

    esp_err_t err = spi_device_polling_transmit(dev_handle_, &t);
    if (err != ESP_OK) {
        dbg::record_spi_err("touch_read", err, 3);
        return 0;
    }
    const uint16_t raw = (static_cast<uint16_t>(t.rx_data[1]) << 8) | t.rx_data[2];
    return static_cast<uint16_t>(raw >> 3) & 0x0FFFU;
}

uint16_t Xpt2046Touch::read_raw_z() {
    if (!initialized_) {
        return 0;
    }
    const int32_t z1 = static_cast<int32_t>(read_channel(0xB1));
    const int32_t z2 = static_cast<int32_t>(read_channel(0xC0));
    const int32_t tz = 4095 + z1 - z2;
    if (tz <= 0 || tz == 4095) {
        return 0;
    }
    return static_cast<uint16_t>(tz);
}

bool Xpt2046Touch::read_raw_xy(uint16_t *out_x, uint16_t *out_y) {
    if (!initialized_ || out_x == nullptr || out_y == nullptr) {
        return false;
    }

    uint16_t xs[5] = {};
    uint16_t ys[5] = {};

    // Lecture factice pour stabiliser Vref / mux avant les 5 mesures médianes
    (void)read_channel(0xD1);
    for (int i = 0; i < 5; ++i) {
        xs[i] = read_channel(0xD1);
    }
    (void)read_channel(0x91);
    for (int i = 0; i < 5; ++i) {
        ys[i] = read_channel((i == 4) ? 0x90 : 0x91);
    }
    // Remise en veille propre (PENIRQ actif)
    (void)read_channel(0x80);

    std::sort(xs, xs + 5);
    std::sort(ys, ys + 5);
    *out_x = xs[2];
    *out_y = ys[2];
    return true;
}

bool Xpt2046Touch::read_raw_xyz(uint16_t *out_x, uint16_t *out_y, uint16_t *out_z) {
    if (!initialized_ || out_x == nullptr || out_y == nullptr || out_z == nullptr) {
        return false;
    }
    const uint16_t z = read_raw_z();
    if (z < 350U) {
        *out_z = z;
        return false;
    }
    *out_z = z;
    return read_raw_xy(out_x, out_y);
}

bool Xpt2046Touch::valid_touch(uint16_t *raw_x, uint16_t *raw_y, uint16_t threshold) {
    if (!initialized_ || raw_x == nullptr || raw_y == nullptr) {
        return false;
    }

    uint16_t z1 = 1;
    uint16_t z2 = 0;
    for (int iter = 0; iter < 8 && z1 > z2; ++iter) {
        z2 = z1;
        z1 = read_raw_z();
        if (z1 == 0) {
            return false;
        }
        vTaskDelay(1);
    }
    if (z1 <= threshold) {
        return false;
    }

    uint16_t x1 = 0;
    uint16_t y1 = 0;
    if (!read_raw_xy(&x1, &y1)) {
        return false;
    }

    vTaskDelay(1);
    if (read_raw_z() <= threshold) {
        return false;
    }

    vTaskDelay(pdMS_TO_TICKS(2));
    uint16_t x2 = 0;
    uint16_t y2 = 0;
    if (!read_raw_xy(&x2, &y2)) {
        return false;
    }

    if (std::abs(static_cast<int32_t>(x1) - static_cast<int32_t>(x2)) > kRawDeadband ||
        std::abs(static_cast<int32_t>(y1) - static_cast<int32_t>(y2)) > kRawDeadband) {
        dbg::record_touch_reject_deadband(x1, y1, x2, y2);
        return false;
    }

    *raw_x = static_cast<uint16_t>((static_cast<uint32_t>(x1) + static_cast<uint32_t>(x2)) / 2U);
    *raw_y = static_cast<uint16_t>((static_cast<uint32_t>(y1) + static_cast<uint32_t>(y2)) / 2U);
    return true;
}

void Xpt2046Touch::convert_raw_xy(uint16_t raw_x, uint16_t raw_y,
                                  uint16_t *out_x, uint16_t *out_y) const {
    if (out_x == nullptr || out_y == nullptr) {
        return;
    }
    uint16_t cal[5] = {};
    taskENTER_CRITICAL(&cal_lock_);
    std::memcpy(cal, cal_data_, sizeof(cal));
    taskEXIT_CRITICAL(&cal_lock_);

    const int32_t x0 = cal[0];
    const int32_t x1 = std::max<int32_t>(cal[1], 1);
    const int32_t y0 = cal[2];
    const int32_t y1 = std::max<int32_t>(cal[3], 1);
    const bool rotate = (cal[4] & 0x01U) != 0U;
    const bool invert_x = (cal[4] & 0x02U) != 0U;
    const bool invert_y = (cal[4] & 0x04U) != 0U;

    const int32_t rx = rotate ? static_cast<int32_t>(raw_y) : static_cast<int32_t>(raw_x);
    const int32_t ry = rotate ? static_cast<int32_t>(raw_x) : static_cast<int32_t>(raw_y);

    int32_t xx = ((rx - x0) * St7796Spi::kWidth) / x1;
    int32_t yy = ((ry - y0) * St7796Spi::kHeight) / y1;

    if (invert_x) {
        xx = St7796Spi::kWidth - xx;
    }
    if (invert_y) {
        yy = St7796Spi::kHeight - yy;
    }

    *out_x = static_cast<uint16_t>(std::clamp<int32_t>(xx, 0, St7796Spi::kWidth - 1));
    *out_y = static_cast<uint16_t>(std::clamp<int32_t>(yy, 0, St7796Spi::kHeight - 1));
}

bool Xpt2046Touch::get_touch(uint16_t *out_x, uint16_t *out_y, uint16_t threshold) {
    if (!initialized_ || out_x == nullptr || out_y == nullptr) {
        return false;
    }
    const int64_t now_ms = esp_timer_get_time() / 1000;
    uint16_t thr = std::max<uint16_t>(threshold, 20U);
    if (press_until_ms_ > now_ms) {
        thr = 20U;
    }

    uint16_t raw_x = 0;
    uint16_t raw_y = 0;
    bool ok = false;
    for (int attempt = 0; attempt < 3; ++attempt) {
        if (valid_touch(&raw_x, &raw_y, thr)) {
            ok = true;
            break;
        }
    }
    if (!ok) {
        press_until_ms_ = 0;
        return false;
    }

    press_until_ms_ = now_ms + 50;
    convert_raw_xy(raw_x, raw_y, out_x, out_y);
    dbg::record_touch_ok(raw_x, raw_y, *out_x, *out_y);
    return true;
}

void Xpt2046Touch::compute_calibration_from_corners(const int32_t corner_xy[8], uint16_t out_cal[5]) {
    if (corner_xy == nullptr || out_cal == nullptr) {
        return;
    }

    const bool rotate =
        std::abs(corner_xy[0] - corner_xy[2]) > std::abs(corner_xy[1] - corner_xy[3]);

    int32_t tx0 = 0;
    int32_t tx1 = 0;
    int32_t ty0 = 0;
    int32_t ty1 = 0;
    if (rotate) {
        tx0 = (corner_xy[1] + corner_xy[3]) / 2;
        tx1 = (corner_xy[5] + corner_xy[7]) / 2;
        ty0 = (corner_xy[0] + corner_xy[4]) / 2;
        ty1 = (corner_xy[2] + corner_xy[6]) / 2;
    } else {
        tx0 = (corner_xy[0] + corner_xy[2]) / 2;
        tx1 = (corner_xy[4] + corner_xy[6]) / 2;
        ty0 = (corner_xy[1] + corner_xy[5]) / 2;
        ty1 = (corner_xy[3] + corner_xy[7]) / 2;
    }

    bool invert_x = false;
    if (tx0 > tx1) {
        std::swap(tx0, tx1);
        invert_x = true;
    }
    bool invert_y = false;
    if (ty0 > ty1) {
        std::swap(ty0, ty1);
        invert_y = true;
    }

    tx1 -= tx0;
    ty1 -= ty0;

    tx0 = std::max<int32_t>(tx0, 1);
    tx1 = std::max<int32_t>(tx1, 1);
    ty0 = std::max<int32_t>(ty0, 1);
    ty1 = std::max<int32_t>(ty1, 1);

    out_cal[0] = static_cast<uint16_t>(tx0);
    out_cal[1] = static_cast<uint16_t>(tx1);
    out_cal[2] = static_cast<uint16_t>(ty0);
    out_cal[3] = static_cast<uint16_t>(ty1);
    out_cal[4] = static_cast<uint16_t>((rotate ? 1U : 0U) |
                                       (invert_x ? 2U : 0U) |
                                       (invert_y ? 4U : 0U));
}

#else  // CONFIG_DSPROAMP_HW_LCD_2X16

Xpt2046Touch::~Xpt2046Touch() = default;
esp_err_t Xpt2046Touch::init() { return ESP_OK; }
esp_err_t Xpt2046Touch::deinit() { return ESP_OK; }
void Xpt2046Touch::set_calibration(const uint16_t cal[5]) { (void)cal; }
void Xpt2046Touch::get_calibration(uint16_t out_cal[5]) const {
    if (out_cal != nullptr) std::memset(out_cal, 0, sizeof(uint16_t) * 5);
}
bool Xpt2046Touch::is_calibration_valid(const uint16_t cal[5]) { (void)cal; return false; }
uint16_t Xpt2046Touch::read_channel(uint8_t cmd) { (void)cmd; return 0; }
uint16_t Xpt2046Touch::read_raw_z() { return 0; }
bool Xpt2046Touch::read_raw_xy(uint16_t *out_x, uint16_t *out_y) {
    (void)out_x; (void)out_y; return false;
}
bool Xpt2046Touch::read_raw_xyz(uint16_t *out_x, uint16_t *out_y, uint16_t *out_z) {
    (void)out_x; (void)out_y; (void)out_z; return false;
}
bool Xpt2046Touch::valid_touch(uint16_t *raw_x, uint16_t *raw_y, uint16_t threshold) {
    (void)raw_x; (void)raw_y; (void)threshold; return false;
}
bool Xpt2046Touch::get_touch(uint16_t *out_x, uint16_t *out_y, uint16_t threshold) {
    (void)out_x; (void)out_y; (void)threshold; return false;
}
void Xpt2046Touch::convert_raw_xy(uint16_t raw_x, uint16_t raw_y,
                                  uint16_t *out_x, uint16_t *out_y) const {
    (void)raw_x; (void)raw_y; (void)out_x; (void)out_y;
}
void Xpt2046Touch::compute_calibration_from_corners(const int32_t corner_xy[8], uint16_t out_cal[5]) {
    (void)corner_xy; (void)out_cal;
}

#endif

}  // namespace dsproamp::ui
