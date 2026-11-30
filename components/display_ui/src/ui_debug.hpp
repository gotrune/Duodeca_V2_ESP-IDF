#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#if (defined(CONFIG_DSPROAMP_DEBUG_DISPLAY) && CONFIG_DSPROAMP_DEBUG_DISPLAY) || \
    defined(DEBUG_DISPLAY) || defined(DEBUG_LCD)
#define DSPROAMP_UI_DEBUG 1
#else
#define DSPROAMP_UI_DEBUG 0
#endif

namespace dsproamp::ui::dbg {

struct UiDebugStats {
    uint32_t spi_tx = 0;
    uint32_t spi_bytes = 0;
    uint32_t dma_chunks = 0;
    uint32_t spi_errors = 0;
    uint32_t bad_windows = 0;
    uint32_t guard_refreshes = 0;
    uint32_t touch_ok = 0;
    uint32_t touch_reject_deadband = 0;
    uint32_t frame_count = 0;
    uint64_t frame_sum_us = 0;
    uint32_t frame_min_us = std::numeric_limits<uint32_t>::max();
    uint32_t frame_max_us = 0;
    int64_t last_report_ms = 0;
};

#if DSPROAMP_UI_DEBUG

inline constexpr const char *kDbgTag = "ui_dbg";

inline UiDebugStats &stats() {
    static UiDebugStats s_stats{};
    return s_stats;
}

inline void record_spi_tx(size_t bytes, bool dma_chunk) {
    UiDebugStats &st = stats();
    ++st.spi_tx;
    st.spi_bytes += static_cast<uint32_t>(bytes);
    if (dma_chunk) {
        ++st.dma_chunks;
    }
}

inline void record_spi_err(const char *op, esp_err_t err, size_t len) {
    if (err == ESP_OK) {
        return;
    }
    UiDebugStats &st = stats();
    ++st.spi_errors;
    ESP_LOGE(kDbgTag, "[SPI ERR] op=%s len=%u err=%s (total=%lu)",
             op ? op : "?", static_cast<unsigned>(len), esp_err_to_name(err),
             static_cast<unsigned long>(st.spi_errors));
}

inline void record_bad_window(int16_t x0, int16_t y0, int16_t x1, int16_t y1) {
    UiDebugStats &st = stats();
    ++st.bad_windows;
    ESP_LOGW(kDbgTag, "[BAD WIN] x0=%d y0=%d x1=%d y1=%d (total=%lu)",
             static_cast<int>(x0), static_cast<int>(y0),
             static_cast<int>(x1), static_cast<int>(y1),
             static_cast<unsigned long>(st.bad_windows));
}

inline void record_guard_refresh() {
    ++stats().guard_refreshes;
}

inline void record_touch_ok(uint16_t raw_x, uint16_t raw_y, uint16_t sx, uint16_t sy) {
    UiDebugStats &st = stats();
    ++st.touch_ok;
    ESP_LOGD(kDbgTag, "[TOUCH OK] raw=(%u,%u) -> screen=(%u,%u)",
             static_cast<unsigned>(raw_x), static_cast<unsigned>(raw_y),
             static_cast<unsigned>(sx), static_cast<unsigned>(sy));
}

inline void record_touch_reject_deadband(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2) {
    UiDebugStats &st = stats();
    ++st.touch_reject_deadband;
    ESP_LOGW(kDbgTag, "[TOUCH REJECT] deadband (%u,%u) vs (%u,%u) (total=%lu)",
             static_cast<unsigned>(x1), static_cast<unsigned>(y1),
             static_cast<unsigned>(x2), static_cast<unsigned>(y2),
             static_cast<unsigned long>(st.touch_reject_deadband));
}

inline void log_page_transition(uint8_t from_page, uint8_t to_page, const char *reason) {
    ESP_LOGI(kDbgTag, "[PAGE] %u -> %u (%s)",
             static_cast<unsigned>(from_page), static_cast<unsigned>(to_page),
             reason ? reason : "switch");
}

inline void log_screen_power(bool screen_off, uint8_t page) {
    ESP_LOGI(kDbgTag, "[SCREEN] off=%d page=%u", screen_off ? 1 : 0,
             static_cast<unsigned>(page));
}

inline void record_frame_and_maybe_report(int64_t start_us, int64_t end_us, int64_t now_ms,
                                          uint8_t page, bool screen_off) {
    UiDebugStats &st = stats();
    const uint32_t dur_us =
        static_cast<uint32_t>(std::max<int64_t>(0, end_us - start_us));
    ++st.frame_count;
    st.frame_sum_us += dur_us;
    if (dur_us < st.frame_min_us) {
        st.frame_min_us = dur_us;
    }
    if (dur_us > st.frame_max_us) {
        st.frame_max_us = dur_us;
    }
    if (dur_us > 80000U) {
        ESP_LOGW(kDbgTag, "[SLOW FRAME] page=%u dur=%lu us",
                 static_cast<unsigned>(page), static_cast<unsigned long>(dur_us));
    }

    if (st.last_report_ms == 0) {
        st.last_report_ms = now_ms;
        return;
    }

    const int64_t elapsed_ms = now_ms - st.last_report_ms;
    if (elapsed_ms < 5000) {
        return;
    }

    const float fps =
        (elapsed_ms > 0)
            ? (static_cast<float>(st.frame_count) * 1000.0f / static_cast<float>(elapsed_ms))
            : 0.0f;
    const uint32_t avg_us =
        (st.frame_count > 0)
            ? static_cast<uint32_t>(st.frame_sum_us / st.frame_count)
            : 0U;
    const uint32_t min_us =
        (st.frame_count > 0) ? st.frame_min_us : 0U;
    const unsigned long stack_hwm_bytes =
        static_cast<unsigned long>(uxTaskGetStackHighWaterMark(nullptr) * sizeof(StackType_t));
    const bool heap_ok = heap_caps_check_integrity_all(false);

    ESP_LOGI(kDbgTag,
             "[UI_DBG] page=%u off=%d fps=%.1f dur_us=(%lu/%lu/%lu) spi=(tx=%lu bytes=%lu dma=%lu err=%lu bad_win=%lu guard=%lu) touch=(ok=%lu rej=%lu) stack_hwm=%lu heap_ok=%d",
             static_cast<unsigned>(page), screen_off ? 1 : 0, static_cast<double>(fps),
             static_cast<unsigned long>(min_us), static_cast<unsigned long>(avg_us),
             static_cast<unsigned long>(st.frame_max_us),
             static_cast<unsigned long>(st.spi_tx), static_cast<unsigned long>(st.spi_bytes),
             static_cast<unsigned long>(st.dma_chunks), static_cast<unsigned long>(st.spi_errors),
             static_cast<unsigned long>(st.bad_windows), static_cast<unsigned long>(st.guard_refreshes),
             static_cast<unsigned long>(st.touch_ok),
             static_cast<unsigned long>(st.touch_reject_deadband),
             stack_hwm_bytes, heap_ok ? 1 : 0);

    st.frame_count = 0;
    st.frame_sum_us = 0;
    st.frame_min_us = std::numeric_limits<uint32_t>::max();
    st.frame_max_us = 0;
    st.last_report_ms = now_ms;
}

#else  // DSPROAMP_UI_DEBUG == 0

inline void record_spi_tx(size_t bytes, bool dma_chunk) {
    (void)bytes;
    (void)dma_chunk;
}
inline void record_spi_err(const char *op, esp_err_t err, size_t len) {
    (void)op;
    (void)err;
    (void)len;
}
inline void record_bad_window(int16_t x0, int16_t y0, int16_t x1, int16_t y1) {
    (void)x0;
    (void)y0;
    (void)x1;
    (void)y1;
}
inline void record_guard_refresh() {}
inline void record_touch_ok(uint16_t raw_x, uint16_t raw_y, uint16_t sx, uint16_t sy) {
    (void)raw_x;
    (void)raw_y;
    (void)sx;
    (void)sy;
}
inline void record_touch_reject_deadband(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2) {
    (void)x1;
    (void)y1;
    (void)x2;
    (void)y2;
}
inline void log_page_transition(uint8_t from_page, uint8_t to_page, const char *reason) {
    (void)from_page;
    (void)to_page;
    (void)reason;
}
inline void log_screen_power(bool screen_off, uint8_t page) {
    (void)screen_off;
    (void)page;
}
inline void record_frame_and_maybe_report(int64_t start_us, int64_t end_us, int64_t now_ms,
                                          uint8_t page, bool screen_off) {
    (void)start_us;
    (void)end_us;
    (void)now_ms;
    (void)page;
    (void)screen_off;
}

#endif  // DSPROAMP_UI_DEBUG

}  // namespace dsproamp::ui::dbg
