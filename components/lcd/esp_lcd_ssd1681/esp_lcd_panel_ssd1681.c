/*
 * SPDX-FileCopyrightText: 2023-2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_lcd_panel_interface.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ssd1681.h"
#include "esp_lcd_ssd1681_commands.h"

#define SSD1681_WIDTH      200
#define SSD1681_HEIGHT     200
#define SSD1681_FRAME_BYTES  (SSD1681_WIDTH * SSD1681_HEIGHT / 8)
#define SSD1681_ROW_BYTES   (SSD1681_WIDTH / 8)

#define SSD1681_RESET_BUSY_TIMEOUT_MS   2000  /* BUSY stays asserted ~10 ms after a reset */
#define SSD1681_POWER_DOWN_TIMEOUT_MS    200

/* Default DC-balance budget when partial_refresh_limit is left at 0: after
 * this many consecutive partial refreshes the driver inserts a full one. */
#define SSD1681_DEFAULT_PARTIAL_BUDGET   10  /* value behind ESP_LCD_SSD1681_PARTIAL_LIMIT_DEFAULT */

static const char *TAG = "ssd1681";

/* Display update sequences (command 0x22), composed as bit fields. The
 * values are the datasheet's official ones and are verified against it in
 * esp_lcd_new_panel_ssd1681(). */
/* 0xF7: FULL with the OTP Mode-1 waveform (temperature compensated). */
static const ssd1681_update_ctrl2_reg_t SEQ_DISPLAY_MODE_1 = {
    .enable_clock = 1, .enable_analog = 1, .load_temperature = 1,
    .load_lut = 1, .display = 1, .disable_analog = 1, .disable_clock = 1,
};
/* 0xC7: FULL with the custom Mode-1 LUT already in the waveform registers. */
static const ssd1681_update_ctrl2_reg_t SEQ_DISPLAY_MODE_1_CUSTOM = {
    .enable_clock = 1, .enable_analog = 1,
    .display = 1, .disable_analog = 1, .disable_clock = 1,
};
/* 0xFC: PARTIAL with the OTP Mode-2 waveform; the charge pump stays on
 * afterwards, the driver powers it down with SEQ_POWER_OFF when BUSY goes
 * idle. */
static const ssd1681_update_ctrl2_reg_t SEQ_DISPLAY_MODE_2_OTP = {
    .enable_clock = 1, .enable_analog = 1, .load_temperature = 1,
    .load_lut = 1, .mode2 = 1, .display = 1,
};
/* 0xCF: PARTIAL with the custom Mode-2 LUT already in the waveform
 * registers. */
static const ssd1681_update_ctrl2_reg_t SEQ_DISPLAY_MODE_2_CUSTOM = {
    .enable_clock = 1, .enable_analog = 1, .mode2 = 1, .display = 1,
    .disable_analog = 1, .disable_clock = 1,
};
/* 0x83: power the charge pump down between updates. */
static const ssd1681_update_ctrl2_reg_t SEQ_POWER_OFF = {
    .enable_clock = 1, .disable_analog = 1, .disable_clock = 1,
};

typedef struct {
    esp_lcd_panel_t base;
    esp_lcd_panel_io_handle_t io;
    int reset_gpio_num;
    bool reset_active_high;
    int busy_gpio_num;
    /* BUSY polarity (SSD1681 modules ship with either BO strap): false =
     * active-high (idle low), true = active-low (idle high). Every level
     * test, the ISR edge and the idle pull derive from this flag. */
    bool busy_low_active;
    esp_lcd_ssd1681_panel_type_t type;
    uint8_t partial_refresh_limit;
    uint8_t partial_refresh_count;
    /* The image on the glass is bistable and survives reset/power loss, but
     * the controller RAM does not. While set, the glass content is unknown
     * to the controller, so only a FULL refresh may run: display mode 2 would
     * compare the new frame against a wrong reference and leave stale pixels. */
    bool needs_full;
    /* 0x21 (RAM content inverse option) changes how the RAM bits are
     * interpreted during a display update. Its effect on the Display Mode 2
     * old/new comparison is not specified, so toggling it marks the glass
     * state unknown and forces the next refresh to be FULL. */
    bool inverted;
    /* Sticky choice made by esp_lcd_ssd1681_set_temperature(): feed the
     * "load temperature" step from the host register 0x1A (0x18 = 0x48)
     * instead of the built-in sensor. Every reset returns 0x18 to POR, so
     * reset()/init() replay the selection together with the cached value. */
    bool host_temperature;
    int16_t host_temperature_c;
    /* 0xFC (PARTIAL with the OTP waveform) leaves the charge pump on; the driver
     * powers it down from esp_lcd_ssd1681_wait_busy() once BUSY goes idle. */
    bool analog_on;
    const uint8_t *partial_lut;   /* NULL = OTP Mode-2 waveform via 0xFC */
    const uint8_t *full_lut;      /* NULL = OTP Mode-1 waveform via 0xF7 */

    /* Target RAM plane of draw_bitmap(), selected with
     * esp_lcd_ssd1681_set_bitmap_plane(). REF (MONO) bypasses the shadows
     * entirely: the caller's buffer is written straight to RAM 0x26. */
    esp_lcd_ssd1681_bitmap_plane_t bitmap_plane;
    /* esp_lcd_panel_mirror(mirror_y) state: reverses the gate scan (0x01
     * bit TB) so plane row 0 displays at the bottom. X mirroring and axis
     * swap are impossible in hardware: the 8 pixels of a RAM byte are a
     * fixed horizontal group. */
    bool mirror_y;
    /* Display Mode 2 "RAM Ping-Pong" (register 0x37, F[6]): the controller
     * maintains the PARTIAL reference plane (RAM 0x26) itself after every mode-2
     * refresh, so only RAM 0x24 is uploaded. ref_valid tracks whether RAM
     * 0x26 is known to hold the frame currently on the glass; mode-1 (FULL)
     * displays do not update it ("not supported for Display Mode 1"), so
     * draw_bitmap() re-synchronizes it from the pre-merge shadow before the
     * next PARTIAL. */
    bool ping_pong;
    bool ref_valid;

    /* Native plane shadows. BW always maps to RAM 0x24.
     * TRICOLOR: second_ram is the RED plane shadow, written to RAM 0x26.
     * MONO: RAM 0x26 is the PARTIAL reference, maintained by the controller
     * (RAM Ping-Pong) and by the driver's auto re-sync; the MONO REF hatch
     * keeps no shadow at all (direct pass-through write). */
    uint8_t *bw_ram;
    uint8_t *second_ram;

    esp_lcd_ssd1681_refresh_done_cb_t refresh_done_cb;
    /* Mode actually started by the last notified sequence; embedded in the
     * panel struct so the ISR has valid event data without allocating.
     * Single writer (task, under lock, before the ISR can fire). */
    esp_lcd_ssd1681_refresh_info_t last_refresh;
    void *refresh_done_ctx;
    volatile bool busy;
    bool sleeping;
    SemaphoreHandle_t lock;    /* serializes the public API across tasks */
} ssd1681_panel_t;

static esp_err_t panel_ssd1681_del(esp_lcd_panel_t *panel);
static esp_err_t panel_ssd1681_reset(esp_lcd_panel_t *panel);
static esp_err_t panel_ssd1681_init(esp_lcd_panel_t *panel);
static esp_err_t panel_ssd1681_draw_bitmap(esp_lcd_panel_t *panel, int x_start, int y_start,
                                           int x_end, int y_end, const void *color_data);
static esp_err_t panel_ssd1681_invert_color(esp_lcd_panel_t *panel, bool invert);
static esp_err_t panel_ssd1681_mirror(esp_lcd_panel_t *panel, bool mirror_x, bool mirror_y);
static esp_err_t panel_ssd1681_swap_xy(esp_lcd_panel_t *panel, bool swap_axes);
static esp_err_t panel_ssd1681_set_gap(esp_lcd_panel_t *panel, int x_gap, int y_gap);
static esp_err_t panel_ssd1681_disp_on_off(esp_lcd_panel_t *panel, bool on_off);

static void busy_isr(void *arg);
static esp_err_t ssd1681_write_lut(ssd1681_panel_t *panel, const uint8_t *lut);
static esp_err_t ssd1681_write_temperature(ssd1681_panel_t *panel, int16_t celsius);
static esp_err_t ssd1681_apply_temperature_source(ssd1681_panel_t *panel);
static esp_err_t ssd1681_poll_busy(ssd1681_panel_t *panel, uint32_t timeout_ms);
static esp_err_t ssd1681_power_down(ssd1681_panel_t *panel);
static esp_err_t ssd1681_start_sequence(ssd1681_panel_t *panel, const ssd1681_update_ctrl2_reg_t *seq, bool notify);
static esp_err_t ssd1681_set_border(ssd1681_panel_t *panel, bool partial);
static esp_err_t ssd1681_set_window(ssd1681_panel_t *panel, int x_start, int y_start, int x_end, int y_end);
static esp_err_t ssd1681_write_driver_output(ssd1681_panel_t *panel);
static esp_err_t ssd1681_write_plane(ssd1681_panel_t *panel, uint8_t cmd, const uint8_t *data, size_t len);

/* SSD1681 data-entry mode 0x03 (AM=0): X updates first. Each byte is 8
 * horizontal pixels of one row, MSB = leftmost pixel. This matches LVGL I1. */
static inline uint8_t *native_addr(uint8_t *buf, int x, int y)
{
    return &buf[y * SSD1681_ROW_BYTES + (x >> 3)];
}

static inline void native_set(uint8_t *buf, int x, int y, bool value)
{
    uint8_t *p = native_addr(buf, x, y);
    const uint8_t mask = (uint8_t)(1u << (7 - (x & 7)));
    if (value) {
        *p |= mask;
    } else {
        *p &= (uint8_t)~mask;
    }
}

static void IRAM_ATTR busy_isr(void *arg)
{
    ssd1681_panel_t *panel = (ssd1681_panel_t *)arg;
    gpio_intr_disable(panel->busy_gpio_num);
    panel->busy = false;
    if (panel->refresh_done_cb) {
        if (panel->refresh_done_cb(&panel->base, &panel->last_refresh, panel->refresh_done_ctx)) {
            portYIELD_FROM_ISR();
        }
    }
}

esp_err_t esp_lcd_ssd1681_register_event_callbacks(esp_lcd_panel_handle_t panel,
                                                   esp_lcd_ssd1681_event_callbacks_t *cbs, void *user_ctx)
{
    ESP_RETURN_ON_FALSE(panel, ESP_ERR_INVALID_ARG, TAG, "invalid panel");
    ssd1681_panel_t *p = __containerof(panel, ssd1681_panel_t, base);
    xSemaphoreTakeRecursive(p->lock, portMAX_DELAY);
    /* NULL cbs = unregister everything, per the header contract. */
    p->refresh_done_cb = cbs ? cbs->on_refresh_done : NULL;
    p->refresh_done_ctx = cbs ? user_ctx : NULL;
    xSemaphoreGiveRecursive(p->lock);
    return ESP_OK;
}

/* Submit a display-update sequence. The BUSY interrupt (and therefore the
 * refresh-done callback) is armed only for actual display updates. The 0x83
 * charge-pump power-down also drives BUSY, but it is not a refresh and must
 * not report completion a second time. Enabling the interrupt only here also
 * keeps it from firing for unrelated SPI traffic. */
static esp_err_t ssd1681_start_sequence(ssd1681_panel_t *panel,
                                        const ssd1681_update_ctrl2_reg_t *seq, bool notify)
{
    if (notify && panel->busy_gpio_num >= 0) {
        panel->busy = true;
        gpio_intr_enable(panel->busy_gpio_num);
    }
    esp_err_t err = esp_lcd_panel_io_tx_param(panel->io, SSD1681_CMD_DISP_UPDATE_CTRL2, &seq->val, 1);
    if (err == ESP_OK) {
        err = esp_lcd_panel_io_tx_param(panel->io, SSD1681_CMD_MASTER_ACTIVATE, NULL, 0);
    }
    if (err != ESP_OK) {
        panel->busy = false;
        if (notify && panel->busy_gpio_num >= 0) {
            gpio_intr_disable(panel->busy_gpio_num);
        }
    }
    return err;
}

static esp_err_t ssd1681_write_lut(ssd1681_panel_t *panel, const uint8_t *lut)
{
    esp_lcd_panel_io_handle_t io = panel->io;
    /* The waveform-settings prefix (VS/TP/SR/RP/FR/XON) goes to command
     * 0x32 in one burst; the analog tail belongs to four separate commands.
     * Sending all 159 bytes to 0x32 would silently truncate the analog
     * settings (the bug this split encodes). */
    ESP_STATIC_ASSERT(SSD1681_LUT_REG_BYTES + SSD1681_LUT_ANALOG_BYTES == SSD1681_LUT_SIZE,
                      "waveform sections must sum to SSD1681_LUT_SIZE");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, SSD1681_CMD_SET_LUT_REG, lut, SSD1681_LUT_REG_BYTES),
                        TAG, "write waveform");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, SSD1681_CMD_SET_END_OPTION,
                        &lut[SSD1681_LUT_REG_BYTES], 1), TAG, "write EOPT");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, SSD1681_CMD_SET_GATE_VOLTAGE,
                        &lut[SSD1681_LUT_REG_BYTES + 1], 1), TAG, "write VGH");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, SSD1681_CMD_SET_SRC_VOLTAGE,
                        &lut[SSD1681_LUT_REG_BYTES + 2], 3), TAG, "write VSH");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, SSD1681_CMD_SET_VCOM,
                        &lut[SSD1681_LUT_REG_BYTES + 5], 1), TAG, "write VCOM");
    return ESP_OK;
}

static esp_err_t ssd1681_set_border(ssd1681_panel_t *panel, bool partial)
{
    /* The border (VBD ring around the active area) pulses with the waveform
     * when it follows the LUT. During a one-phase partial refresh that would
     * show as a border blink, so the vendor partial sequence lets VBD follow
     * VCOM instead. */
    uint8_t level = partial ? SSD1681_PARAM_BORDER_FOLLOW_VCOM : SSD1681_PARAM_BORDER_FOLLOW_LUT;
    return esp_lcd_panel_io_tx_param(panel->io, SSD1681_CMD_SET_BORDER_WAVEFORM, &level, 1);
}

/* Arm the Display Mode 2 "RAM Ping-Pong" (register 0x37, F[6]): with it the
 * controller keeps the displayed frame as the next PARTIAL reference, so only
 * RAM 0x24 is ever uploaded. Every (soft or hard) reset clears the register
 * back to POR, so both reset() and init() re-arm it. The remaining bytes
 * A..J stay at their POR values, matching the vendor partial-refresh path. */
static esp_err_t ssd1681_enable_ping_pong(ssd1681_panel_t *panel)
{
    return esp_lcd_panel_io_tx_param(panel->io, SSD1681_CMD_WRITE_DISPLAY_OPTION,
    (uint8_t[]) {
        0x00, 0x00, 0x00, 0x00, 0x00,
              SSD1681_PARAM_PINGPONG_ENABLE,
              0x00, 0x00, 0x00, 0x00
    }, 10);
}

/* One single point of truth for the BUSY level, derived from the configured
 * polarity (SSD1681 modules exist with either BO strap). */
static inline bool busy_is_active(const ssd1681_panel_t *panel)
{
    return gpio_get_level(panel->busy_gpio_num) == (panel->busy_low_active ? 0 : 1);
}

static esp_err_t ssd1681_poll_busy(ssd1681_panel_t *panel, uint32_t timeout_ms)
{
    /* SSD1681 asserts BUSY while working. Poll the pin like the vendor
     * code: relying only on the ISR misses the edge if BUSY never went
     * active, and the wrong idle pull on an open-drain line can keep the
     * flag stuck. */
    TickType_t start = xTaskGetTickCount();
    vTaskDelay(pdMS_TO_TICKS(1));
    while (panel->busy_gpio_num >= 0 && busy_is_active(panel)) {
        if ((xTaskGetTickCount() - start) > pdMS_TO_TICKS(timeout_ms)) {
            ESP_LOGE(TAG, "busy wait timed out");
            panel->busy = false;
            if (panel->busy_gpio_num >= 0) {
                gpio_intr_disable(panel->busy_gpio_num);
            }
            return ESP_ERR_TIMEOUT;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    panel->busy = false;
    return ESP_OK;
}

/* Best-effort charge-pump power-down after a 0xFC partial refresh (which leaves
 * the analog section enabled). The next update sequence re-enables it anyway. */
static esp_err_t ssd1681_power_down(ssd1681_panel_t *panel)
{
    if (!panel->analog_on) {
        return ESP_OK;
    }
    panel->analog_on = false;
    /* No refresh-done callback for the power-down pulse: it is not a new
     * frame on the glass, and poll_busy() watches BUSY directly. */
    esp_err_t err = ssd1681_start_sequence(panel, &SEQ_POWER_OFF, false);
    if (err == ESP_OK) {
        err = ssd1681_poll_busy(panel, SSD1681_POWER_DOWN_TIMEOUT_MS);
    }
    return err;
}

esp_err_t esp_lcd_ssd1681_wait_busy(esp_lcd_panel_handle_t panel, uint32_t timeout_ms)
{
    ESP_RETURN_ON_FALSE(panel, ESP_ERR_INVALID_ARG, TAG, "invalid panel");
    ssd1681_panel_t *p = __containerof(panel, ssd1681_panel_t, base);
    esp_err_t ret = ESP_OK;
    xSemaphoreTakeRecursive(p->lock, portMAX_DELAY);
    if (p->sleeping) {
        ESP_LOGW(TAG, "BUSY stays asserted in deep sleep; wake the panel first");
        ret = ESP_ERR_INVALID_STATE;
    } else {
        ret = ssd1681_poll_busy(p, timeout_ms);
        if (ret == ESP_OK) {
            ret = ssd1681_power_down(p);
        } else {
            /* The waveform did not finish: the DC state of the film and the
             * controller state are unknown, force a full refresh next time. */
            p->needs_full = true;
            p->ref_valid = false;
        }
    }
    xSemaphoreGiveRecursive(p->lock);
    return ret;
}

static esp_err_t ssd1681_set_window(ssd1681_panel_t *panel, int x_start, int y_start, int x_end, int y_end)
{
    esp_lcd_panel_io_handle_t io = panel->io;
    /* X coordinates are byte addresses; require byte-aligned requested areas. */
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, SSD1681_CMD_SET_RAMX_START_END,
    (uint8_t[]) {
        (uint8_t)(x_start >> 3), (uint8_t)(x_end >> 3)
    }, 2), TAG, "RAM X window");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, SSD1681_CMD_SET_RAMY_START_END,
    (uint8_t[]) {
        (uint8_t)(y_start & 0xff), (uint8_t)(y_start >> 8),
        (uint8_t)(y_end & 0xff), (uint8_t)(y_end >> 8)
    }, 4), TAG, "RAM Y window");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, SSD1681_CMD_SET_INIT_X_ADDR,
    (uint8_t[]) {
        (uint8_t)(x_start >> 3)
    }, 1), TAG, "RAM X cursor");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, SSD1681_CMD_SET_INIT_Y_ADDR,
    (uint8_t[]) {
        (uint8_t)(y_start & 0xff), (uint8_t)(y_start >> 8)
    }, 2), TAG, "RAM Y cursor");
    return ESP_OK;
}

static esp_err_t ssd1681_write_plane(ssd1681_panel_t *panel, uint8_t cmd, const uint8_t *data, size_t len)
{
    /* esp_lcd_panel_io_tx_color() may use DMA; the native planes are allocated
     * from DMA-capable memory so no bounce buffer is needed. */
    return esp_lcd_panel_io_tx_color(panel->io, cmd, data, len);
}

/* TRICOLOR only: upload the RED plane shadow (RAM 0x26). On MONO, RAM 0x26
 * is the PARTIAL reference maintained by the controller (RAM Ping-Pong) and
 * callers never write it by hand. */
static esp_err_t ssd1681_write_second_plane(ssd1681_panel_t *panel)
{
    return ssd1681_write_plane(panel, SSD1681_CMD_WRITE_RED_RAM, panel->second_ram, SSD1681_FRAME_BYTES);
}

esp_err_t esp_lcd_ssd1681_refresh_screen(esp_lcd_panel_handle_t panel, esp_lcd_ssd1681_refresh_mode_t mode)
{
    ESP_RETURN_ON_FALSE(panel, ESP_ERR_INVALID_ARG, TAG, "invalid panel");
    ssd1681_panel_t *p = __containerof(panel, ssd1681_panel_t, base);
    esp_err_t ret = ESP_OK;
    xSemaphoreTakeRecursive(p->lock, portMAX_DELAY);
    if (p->sleeping) {
        ESP_LOGE(TAG, "panel is asleep");
        ret = ESP_ERR_INVALID_STATE;
        goto out;
    }
    if (p->busy) {
        ESP_LOGE(TAG, "previous refresh not finished");
        ret = ESP_ERR_NOT_FINISHED;
        goto out;
    }

    bool use_partial = (mode == SSD1681_REFRESH_PARTIAL);
    if (use_partial && p->type == SSD1681_PANEL_TRICOLOR) {
        /* 0x26 holds the RED plane: no reference frame, no partial refresh
         * (warned once at panel creation). */
        use_partial = false;
    }
    if (use_partial && p->needs_full) {
        ESP_LOGI(TAG, "glass content unknown to the controller, running FULL");
        use_partial = false;
    }
    uint8_t budget = p->partial_refresh_limit ? p->partial_refresh_limit : SSD1681_DEFAULT_PARTIAL_BUDGET;
    if (use_partial && budget != ESP_LCD_SSD1681_PARTIAL_LIMIT_MANUAL && p->partial_refresh_count >= budget) {
        /* Too many partial refreshes in a row would grey out the film. */
        ESP_LOGI(TAG, "partial refresh budget exhausted, doing full refresh");
        use_partial = false;
    }

    const ssd1681_update_ctrl2_reg_t *seq;
    if (use_partial) {
        ret = ssd1681_set_border(p, true);
        if (ret != ESP_OK) {
            goto out;
        }
        /* RAM 0x26 was re-synced by the draw that produced this frame (or
         * the controller kept it current through the last mode-2 refresh);
         * nothing else to prepare. */
        if (p->partial_lut) {
            /* Custom waveform: NOT temperature compensated (sequence 0xCF
             * never reloads the temperature value). */
            ret = ssd1681_write_lut(p, p->partial_lut);
            if (ret != ESP_OK) {
                goto out;
            }
            seq = &SEQ_DISPLAY_MODE_2_CUSTOM;
            p->analog_on = false;
        } else {
            /* OTP Mode-2 waveform: temperature compensated, panel-matched.
             * Sequence 0xFC leaves the charge pump on; it is powered down by
             * esp_lcd_ssd1681_wait_busy() or the next sequence. */
            seq = &SEQ_DISPLAY_MODE_2_OTP;
            p->analog_on = true;
        }
        p->partial_refresh_count++;
    } else {
        /* 0xF7 reloads the temperature-selected OTP waveform and displays it;
         * 0xC7 displays the current (custom) LUT in mode 1 without reloading
         * the temperature. Either way every pixel is driven through the whole
         * flash/anti-ghost sequence. */
        ret = ssd1681_set_border(p, false);
        if (ret != ESP_OK) {
            goto out;
        }
        if (p->full_lut) {
            /* Custom mode-1 waveform: NOT temperature compensated (sequence
             * 0xC7 never reloads the temperature value). */
            ret = ssd1681_write_lut(p, p->full_lut);
            if (ret != ESP_OK) {
                goto out;
            }
            seq = &SEQ_DISPLAY_MODE_1_CUSTOM;
        } else {
            seq = &SEQ_DISPLAY_MODE_1;
        }
        p->analog_on = false;   /* 0xF7 and 0xC7 both power down by themselves */
        p->partial_refresh_count = 0;
        p->needs_full = false;
        /* Mode 1 does not update the ping-pong reference (datasheet remark);
         * the driver re-syncs it before the next PARTIAL. */
        p->ref_valid = false;
    }

    p->last_refresh.mode = use_partial ? SSD1681_REFRESH_PARTIAL : SSD1681_REFRESH_FULL;
    ret = ssd1681_start_sequence(p, seq, true);
    if (ret != ESP_OK) {
        /* The sequence may be half-sent; the controller state is unknown. */
        p->needs_full = true;
    }
out:
    xSemaphoreGiveRecursive(p->lock);
    return ret;
}

esp_err_t esp_lcd_new_panel_ssd1681(const esp_lcd_panel_io_handle_t io,
                                    const esp_lcd_panel_dev_config_t *panel_dev_config,
                                    esp_lcd_panel_handle_t *ret_panel)
{
    ESP_RETURN_ON_FALSE(io && panel_dev_config && ret_panel && panel_dev_config->vendor_config,
                        ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    const esp_lcd_ssd1681_config_t *cfg = panel_dev_config->vendor_config;
    ESP_RETURN_ON_FALSE(cfg->busy_gpio_num >= 0, ESP_ERR_NOT_SUPPORTED, TAG,
                        "BUSY pin is required for safe waveform completion");
    ESP_RETURN_ON_FALSE(cfg->type == SSD1681_PANEL_MONO || cfg->type == SSD1681_PANEL_TRICOLOR,
                        ESP_ERR_INVALID_ARG, TAG, "invalid panel type");

    /* C bit-field allocation order is implementation-defined; GCC/Clang on
     * the little-endian ESP targets allocate from the LSB, which the 0x22
     * sequence structs rely on. Verify the composed bytes against the
     * datasheet's official sequence values once, so any compiler surprise
     * becomes a loud panel-creation error instead of corrupted driving. */
    ESP_RETURN_ON_FALSE(SEQ_DISPLAY_MODE_1.val == 0xF7 &&
                        SEQ_DISPLAY_MODE_1_CUSTOM.val == 0xC7 &&
                        SEQ_DISPLAY_MODE_2_OTP.val == 0xFC &&
                        SEQ_DISPLAY_MODE_2_CUSTOM.val == 0xCF &&
                        SEQ_POWER_OFF.val == 0x83,
                        ESP_ERR_INVALID_STATE, TAG, "0x22 bit-field layout mismatch");

    ssd1681_panel_t *p = heap_caps_calloc(1, sizeof(ssd1681_panel_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    ESP_RETURN_ON_FALSE(p, ESP_ERR_NO_MEM, TAG, "no memory for panel");
    p->io = io;
    p->reset_gpio_num = panel_dev_config->reset_gpio_num;
    p->reset_active_high = panel_dev_config->flags.reset_active_high;
    p->busy_gpio_num = cfg->busy_gpio_num;
    p->busy_low_active = cfg->busy_low_active;
    p->type = cfg->type;
    if (p->type == SSD1681_PANEL_TRICOLOR) {
        ESP_LOGW(TAG, "tri-color panel: PARTIAL requests always run as FULL (RAM 0x26 holds the RED plane)");
    }
    p->partial_refresh_limit = cfg->partial_refresh_limit;
    p->partial_lut = cfg->partial_lut;
    p->full_lut = cfg->full_lut;
    /* RAM Ping-Pong is a Display Mode 2 feature: mono panels only. */
    p->ping_pong = (cfg->type == SSD1681_PANEL_MONO);
    p->needs_full = true;
    p->ref_valid = false;
    p->busy = false;
    p->sleeping = false;
    p->analog_on = false;
    p->lock = xSemaphoreCreateRecursiveMutex();
    if (!p->lock) {
        free(p);
        ESP_LOGE(TAG, "no memory for panel lock");
        return ESP_ERR_NO_MEM;
    }

    p->bw_ram = heap_caps_calloc(1, SSD1681_FRAME_BYTES, MALLOC_CAP_DMA);
    /* RAM 0x26 on MONO is the controller-managed PARTIAL reference (no
     * shadow; the REF hatch writes the caller's buffer directly).
     * TRICOLOR uses a shadow for the RED plane from the start. */
    const bool need_second_plane = (p->type == SSD1681_PANEL_TRICOLOR);
    if (need_second_plane) {
        p->second_ram = heap_caps_calloc(1, SSD1681_FRAME_BYTES, MALLOC_CAP_DMA);
    }
    if (!p->bw_ram || (need_second_plane && !p->second_ram)) {
        free(p->bw_ram);
        free(p->second_ram);
        vSemaphoreDelete(p->lock);
        free(p);
        ESP_LOGE(TAG, "no memory for frame planes");
        return ESP_ERR_NO_MEM;
    }

    if (p->reset_gpio_num >= 0) {
        gpio_config_t rst = {
            .pin_bit_mask = 1ULL << p->reset_gpio_num,
            .mode = GPIO_MODE_OUTPUT,
        };
        esp_err_t err = gpio_config(&rst);
        if (err != ESP_OK) {
            free(p->bw_ram); free(p->second_ram); vSemaphoreDelete(p->lock); free(p);
            return err;
        }
    }
    /* Idle level = !active level: bias the line so a disconnected BUSY
     * reads idle rather than permanently busy, and end the waveform on the
     * edge that returns the line to idle. */
    gpio_config_t busy = {
        .pin_bit_mask = 1ULL << p->busy_gpio_num,
        .mode = GPIO_MODE_INPUT,
        .intr_type = p->busy_low_active ? GPIO_INTR_POSEDGE : GPIO_INTR_NEGEDGE,
    };
    if (p->busy_low_active) {
        busy.pull_up_en = GPIO_PULLUP_ENABLE;
    } else {
        busy.pull_down_en = GPIO_PULLDOWN_ENABLE;
    }
    esp_err_t err = gpio_config(&busy);
    if (err != ESP_OK) {
        goto fail;
    }
    err = gpio_isr_handler_add(p->busy_gpio_num, busy_isr, p);
    if (err != ESP_OK) {
        goto fail;
    }
    gpio_intr_disable(p->busy_gpio_num);

    p->base.del = panel_ssd1681_del;
    p->base.reset = panel_ssd1681_reset;
    p->base.init = panel_ssd1681_init;
    p->base.draw_bitmap = panel_ssd1681_draw_bitmap;
    p->base.invert_color = panel_ssd1681_invert_color;
    p->base.mirror = panel_ssd1681_mirror;
    p->base.swap_xy = panel_ssd1681_swap_xy;
    p->base.set_gap = panel_ssd1681_set_gap;
    p->base.disp_on_off = panel_ssd1681_disp_on_off;
    *ret_panel = &p->base;
    return ESP_OK;

fail:
    if (p->reset_gpio_num >= 0) {
        gpio_reset_pin(p->reset_gpio_num);
    }
    gpio_reset_pin(p->busy_gpio_num);
    free(p->bw_ram);
    free(p->second_ram);
    vSemaphoreDelete(p->lock);
    free(p);
    return err;
}

static esp_err_t panel_ssd1681_del(esp_lcd_panel_t *panel)
{
    ssd1681_panel_t *p = __containerof(panel, ssd1681_panel_t, base);
    xSemaphoreTakeRecursive(p->lock, portMAX_DELAY);
    if (p->busy_gpio_num >= 0) {
        gpio_isr_handler_remove(p->busy_gpio_num);
        gpio_reset_pin(p->busy_gpio_num);
    }
    if (p->reset_gpio_num >= 0) {
        gpio_reset_pin(p->reset_gpio_num);
    }
    free(p->bw_ram);
    free(p->second_ram);
    xSemaphoreGiveRecursive(p->lock);
    vSemaphoreDelete(p->lock);
    free(p);
    return ESP_OK;
}

static esp_err_t panel_ssd1681_reset(esp_lcd_panel_t *panel)
{
    ssd1681_panel_t *p = __containerof(panel, ssd1681_panel_t, base);
    esp_err_t ret = ESP_OK;
    xSemaphoreTakeRecursive(p->lock, portMAX_DELAY);
    if (p->busy) {
        /* Toggling reset during a waveform corrupts the drive and stresses
         * the charge pump. */
        ESP_LOGE(TAG, "cannot reset while refreshing");
        ret = ESP_ERR_INVALID_STATE;
        goto out;
    }
    if (p->reset_gpio_num >= 0) {
        gpio_set_level(p->reset_gpio_num, p->reset_active_high);
        vTaskDelay(pdMS_TO_TICKS(10));
        gpio_set_level(p->reset_gpio_num, !p->reset_active_high);
    } else {
        esp_lcd_panel_io_tx_param(p->io, SSD1681_CMD_SWRST, NULL, 0);
    }
    vTaskDelay(pdMS_TO_TICKS(10));
    /* RAM survives a hardware reset but no longer matches the glass. All
     * registers, including the RAM content option, return to their POR. */
    p->sleeping = false;
    p->needs_full = true;
    p->inverted = false;
    p->analog_on = false;
    p->ref_valid = false;
    if (p->ping_pong) {
        /* The reset cleared register 0x37 back to POR: re-arm the
         * controller-managed PARTIAL reference. */
        ret = ssd1681_enable_ping_pong(p);
        if (ret != ESP_OK) {
            goto out;
        }
    }
    if (p->host_temperature) {
        /* The reset also dropped the temperature source selection: replay
         * it and the cached host reading. */
        ret = ssd1681_apply_temperature_source(p);
        if (ret != ESP_OK) {
            goto out;
        }
    }
    ret = ssd1681_poll_busy(p, SSD1681_RESET_BUSY_TIMEOUT_MS);
out:
    xSemaphoreGiveRecursive(p->lock);
    return ret;
}

static esp_err_t panel_ssd1681_init(esp_lcd_panel_t *panel)
{
    ssd1681_panel_t *p = __containerof(panel, ssd1681_panel_t, base);
    esp_lcd_panel_io_handle_t io = p->io;
    esp_err_t ret = ESP_OK;
    xSemaphoreTakeRecursive(p->lock, portMAX_DELAY);
    if (p->sleeping) {
        /* Deep sleep ignores the SPI interface; a reset is required first
         * (esp_lcd_panel_disp_on_off(panel, true) does both). */
        ESP_LOGE(TAG, "panel is asleep; reset it before init");
        ret = ESP_ERR_INVALID_STATE;
        goto out;
    }

    ESP_GOTO_ON_ERROR(esp_lcd_panel_io_tx_param(io, SSD1681_CMD_SWRST, NULL, 0), out, TAG, "soft reset");
    ESP_GOTO_ON_ERROR(ssd1681_poll_busy(p, SSD1681_RESET_BUSY_TIMEOUT_MS), out, TAG, "wait after soft reset");
    p->sleeping = false;
    p->analog_on = false;
    p->needs_full = true;
    p->inverted = false;   /* SWRST restores the RAM content option to POR */

    ESP_GOTO_ON_ERROR(ssd1681_write_driver_output(p), out, TAG, "driver output");
    ESP_GOTO_ON_ERROR(esp_lcd_panel_io_tx_param(io, SSD1681_CMD_DATA_ENTRY_MODE,
    (uint8_t[]) {
        SSD1681_PARAM_DATA_ENTRY_MODE_Y_X
    }, 1), out, TAG, "data entry");
    ESP_GOTO_ON_ERROR(ssd1681_set_window(p, 0, 0, SSD1681_WIDTH - 1, SSD1681_HEIGHT - 1), out, TAG, "full RAM window");
    ESP_GOTO_ON_ERROR(ssd1681_set_border(p, false), out, TAG, "border waveform");
    ESP_GOTO_ON_ERROR(ssd1681_apply_temperature_source(p), out, TAG, "temperature source");

    if (p->ping_pong) {
        /* Display Mode 2 "RAM Ping-Pong": with F[6] set, the controller
         * itself keeps the displayed frame as the reference of the next
         * partial refresh, so the application only writes RAM 0x24. The
         * register is cleared by every (soft) reset, hence reprogrammed
         * here. reset() re-arms it as well, for callers that reset without
         * re-running init(). */
        ESP_GOTO_ON_ERROR(ssd1681_enable_ping_pong(p), out, TAG, "enable RAM ping-pong");
    }

    /* Boot shadows to clean white and upload: BW = 1 (LUT1 white); RED off
     * on TRICOLOR. RAM 0x26 on MONO needs no clear here: ref_valid is
     * false, so the first PARTIAL-eligible draw re-seeds it from the
     * shadow anyway, and every FULL refresh that follows invalidates it
     * again. */
    memset(p->bw_ram, 0xff, SSD1681_FRAME_BYTES);
    ESP_GOTO_ON_ERROR(ssd1681_write_plane(p, SSD1681_CMD_WRITE_BW_RAM, p->bw_ram, SSD1681_FRAME_BYTES),
                      out, TAG, "clear BW RAM");
    if (p->type == SSD1681_PANEL_TRICOLOR) {
        memset(p->second_ram, 0x00, SSD1681_FRAME_BYTES);
        ESP_GOTO_ON_ERROR(ssd1681_write_second_plane(p), out, TAG, "clear RED RAM");
    }
    p->partial_refresh_count = 0;
    p->ref_valid = false;
out:
    xSemaphoreGiveRecursive(p->lock);
    return ret;
}

/* 0x01 (Driver Output Control): A[8:0] = gate lines - 1, B[0] = TB. The MUX
 * field is fixed at the panel's 200 gates (see the geometry note on
 * esp_lcd_ssd1681_config_t); only the scan direction is runtime state. */
static esp_err_t ssd1681_write_driver_output(ssd1681_panel_t *p)
{
    const uint8_t scan = p->mirror_y ? SSD1681_OUTPUT_CTRL_TB_SCAN_REVERSE : 0x00;
    return esp_lcd_panel_io_tx_param(p->io, SSD1681_CMD_OUTPUT_CTRL,
    (uint8_t[]) {
        (uint8_t)(SSD1681_HEIGHT - 1), 0x00, scan
    }, 3);
}

/* Upload the merged plane shadows with a full RAM window. TRICOLOR puts the
 * RED shadow in 0x26 next to the BW plane; on MONO only RAM 0x24 goes up
 * (the reference is controller-maintained, or seeded directly by the REF
 * hatch in draw_bitmap). */
static esp_err_t ssd1681_upload_planes(ssd1681_panel_t *p)
{
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(p->io, SSD1681_CMD_DATA_ENTRY_MODE,
    (uint8_t[]) {
        SSD1681_PARAM_DATA_ENTRY_MODE_Y_X
    }, 1), TAG, "data entry");
    ESP_RETURN_ON_ERROR(ssd1681_set_window(p, 0, 0, SSD1681_WIDTH - 1, SSD1681_HEIGHT - 1), TAG, "set RAM window");
    ESP_RETURN_ON_ERROR(ssd1681_write_plane(p, SSD1681_CMD_WRITE_BW_RAM, p->bw_ram, SSD1681_FRAME_BYTES),
                        TAG, "write BW plane");
    if (p->type == SSD1681_PANEL_TRICOLOR) {
        ESP_RETURN_ON_ERROR(ssd1681_write_second_plane(p), TAG, "write RED plane");
    }
    return ESP_OK;
}

/* Inject a host-side temperature into the controller's temperature register
 * (command 0x1A), so the "load temperature" step of the next update sequence
 * selects the matching OTP waveform slot. The register holds a 12-bit
 * fixed-point value (celsius * 16, two's complement) in the top 12 bits of
 * two data bytes: A11..A4, then A3..A0 << 4. */
static esp_err_t ssd1681_write_temperature(ssd1681_panel_t *p, int16_t celsius)
{
    if (celsius > 127) {
        celsius = 127;
    } else if (celsius < -128) {
        celsius = -128;
    }
    const int32_t reg = (int32_t)celsius * 16;
    const uint8_t data[2] = {
        (uint8_t)((reg >> 4) & 0xff),
        (uint8_t)((reg & 0x0f) << 4),
    };
    return esp_lcd_panel_io_tx_param(p->io, SSD1681_CMD_WRITE_TEMPERATURE, data, 2);
}

/* Program the temperature source (0x18) and, for the host source, the
 * cached reading into 0x1A. Called from init()/reset() because every reset
 * returns 0x18 to its POR value (internal sensor), and from
 * esp_lcd_ssd1681_set_temperature(). */
static esp_err_t ssd1681_apply_temperature_source(ssd1681_panel_t *p)
{
    const uint8_t source = p->host_temperature ? SSD1681_PARAM_TEMP_HOST
                           : SSD1681_PARAM_TEMP_INTERNAL;
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(p->io, SSD1681_CMD_SET_TEMP_SENSOR, &source, 1),
                        TAG, "temperature source");
    if (p->host_temperature) {
        ESP_RETURN_ON_ERROR(ssd1681_write_temperature(p, p->host_temperature_c),
                            TAG, "host temperature");
    }
    return ESP_OK;
}

esp_err_t esp_lcd_ssd1681_set_temperature(esp_lcd_panel_handle_t panel, int16_t celsius)
{
    ESP_RETURN_ON_FALSE(panel, ESP_ERR_INVALID_ARG, TAG, "invalid panel");
    ssd1681_panel_t *p = __containerof(panel, ssd1681_panel_t, base);
    esp_err_t ret = ESP_OK;
    xSemaphoreTakeRecursive(p->lock, portMAX_DELAY);
    if (p->busy || p->sleeping) {
        /* Writes are dropped while a waveform runs and the interface is
         * dead in deep sleep; the shadow would desync from the registers. */
        ESP_LOGE(TAG, "cannot set temperature while %s", p->sleeping ? "asleep" : "refreshing");
        ret = ESP_ERR_INVALID_STATE;
        goto out;
    }
    if (celsius > 127) {
        celsius = 127;
    } else if (celsius < -128) {
        celsius = -128;
    }
    /* The first call switches the "load temperature" step from the
     * built-in sensor to the host register (0x18 = 0x48); the choice is
     * sticky for this panel handle and replayed by reset()/init(). */
    const bool was_host = p->host_temperature;
    const int16_t was_c = p->host_temperature_c;
    p->host_temperature = true;
    p->host_temperature_c = celsius;
    ret = ssd1681_apply_temperature_source(p);
    if (ret != ESP_OK) {
        p->host_temperature = was_host;
        p->host_temperature_c = was_c;
    }
out:
    xSemaphoreGiveRecursive(p->lock);
    return ret;
}

/* Select the RAM plane written by the following draw_bitmap() calls. */
esp_err_t esp_lcd_ssd1681_set_bitmap_plane(
    esp_lcd_panel_handle_t panel,
    esp_lcd_ssd1681_bitmap_plane_t plane)
{
    ESP_RETURN_ON_FALSE(panel, ESP_ERR_INVALID_ARG, TAG, "invalid panel");
    ssd1681_panel_t *p = __containerof(panel, ssd1681_panel_t, base);
    ESP_RETURN_ON_FALSE(plane == SSD1681_BITMAP_PLANE_BW || plane == SSD1681_BITMAP_PLANE_RED
                        || plane == SSD1681_BITMAP_PLANE_REF,
                        ESP_ERR_INVALID_ARG, TAG, "invalid plane");
    if (plane == SSD1681_BITMAP_PLANE_RED) {
        ESP_RETURN_ON_FALSE(p->type == SSD1681_PANEL_TRICOLOR, ESP_ERR_NOT_SUPPORTED, TAG,
                            "the RED plane is TRICOLOR-only");
    }
    if (plane == SSD1681_BITMAP_PLANE_REF) {
        ESP_RETURN_ON_FALSE(p->type == SSD1681_PANEL_MONO, ESP_ERR_NOT_SUPPORTED, TAG,
                            "TRICOLOR has no PARTIAL reference; write the RED plane instead");
    }
    xSemaphoreTakeRecursive(p->lock, portMAX_DELAY);
    p->bitmap_plane = plane;
    xSemaphoreGiveRecursive(p->lock);
    return ESP_OK;
}

static esp_err_t panel_ssd1681_draw_bitmap(esp_lcd_panel_t *panel, int x_start, int y_start,
                                           int x_end, int y_end, const void *color_data)
{
    ssd1681_panel_t *p = __containerof(panel, ssd1681_panel_t, base);
    ESP_RETURN_ON_FALSE(color_data, ESP_ERR_INVALID_ARG, TAG, "null bitmap");
    esp_err_t ret = ESP_OK;
    xSemaphoreTakeRecursive(p->lock, portMAX_DELAY);
    if (p->busy || p->sleeping) {
        ESP_LOGE(TAG, "panel busy or asleep");
        ret = ESP_ERR_INVALID_STATE;
        goto out;
    }
    if (x_start < 0 || y_start < 0 || x_end > SSD1681_WIDTH || y_end > SSD1681_HEIGHT
            || x_start >= x_end || y_start >= y_end) {
        ESP_LOGE(TAG, "invalid area");
        ret = ESP_ERR_INVALID_ARG;
        goto out;
    }
    const uint8_t *src = color_data;
    const int w = x_end - x_start;
    const int h = y_end - y_start;

    if (p->bitmap_plane == SSD1681_BITMAP_PLANE_REF) {
        /* MONO escape hatch: assert "the glass shows exactly this frame".
         * Pure mechanism - the driver stores nothing and merges nothing;
         * the whole plane must be declared, because ref_valid is a plane-
         * wide promise. The buffer is written to RAM 0x26 as-is and must
         * therefore be DMA-capable (same contract as esp_lcd SPI panels). */
        if (x_start != 0 || y_start != 0 || x_end != SSD1681_WIDTH || y_end != SSD1681_HEIGHT) {
            ESP_LOGE(TAG, "the REF plane only accepts the full frame (reference validity is all-or-nothing)");
            ret = ESP_ERR_INVALID_ARG;
            goto out;
        }
        ESP_GOTO_ON_ERROR(esp_lcd_panel_io_tx_param(p->io, SSD1681_CMD_DATA_ENTRY_MODE,
        (uint8_t[]) {
            SSD1681_PARAM_DATA_ENTRY_MODE_Y_X
        }, 1), out, TAG, "data entry");
        ESP_GOTO_ON_ERROR(ssd1681_set_window(p, 0, 0, SSD1681_WIDTH - 1, SSD1681_HEIGHT - 1),
                          out, TAG, "set RAM window");
        ESP_GOTO_ON_ERROR(ssd1681_write_plane(p, SSD1681_CMD_WRITE_RED_RAM, src,
                                              SSD1681_FRAME_BYTES),
                          out, TAG, "write reference plane");
        p->ref_valid = true;
        goto out;
    }

    if (p->ping_pong && !p->ref_valid) {
        /* Re-sync the PARTIAL reference plane (RAM 0x26) before the merge:
         * at this point bw_ram still holds the previous frame, which is
         * what the glass shows. Display Mode 1 (FULL) refreshes do not
         * update the ping-pong reference (datasheet: "the RAM Ping-Pong
         * function is not supported for Display Mode 1"), and neither do
         * init/reset, so after those this runs once; consecutive PARTIAL
         * refreshes are then maintained by the controller itself. */
        ESP_GOTO_ON_ERROR(esp_lcd_panel_io_tx_param(p->io, SSD1681_CMD_DATA_ENTRY_MODE,
        (uint8_t[]) {
            SSD1681_PARAM_DATA_ENTRY_MODE_Y_X
        }, 1), out, TAG, "data entry");
        ESP_GOTO_ON_ERROR(ssd1681_set_window(p, 0, 0, SSD1681_WIDTH - 1, SSD1681_HEIGHT - 1),
                          out, TAG, "set RAM window");
        ESP_GOTO_ON_ERROR(ssd1681_write_plane(p, SSD1681_CMD_WRITE_RED_RAM, p->bw_ram,
                                              SSD1681_FRAME_BYTES),
                          out, TAG, "re-sync reference plane");
        p->ref_valid = true;
    }

    /* Merge the buffer into the selected plane's shadow. REF was handled
     * above without touching any shadow; on MONO the selection here is
     * always BW (set_bitmap_plane() rejects RED). */
    uint8_t *dst = p->bw_ram;
    if (p->bitmap_plane == SSD1681_BITMAP_PLANE_RED) {
        dst = p->second_ram;
    }

    /* Native format: 1 bit per pixel, rows top to bottom, MSB =
     * leftmost; BW plane bit 1 = white, RED plane bit 1 = red. */
    if ((w & 7) == 0 && (x_start & 7) == 0) {
        size_t src_stride = w >> 3;
        const uint8_t *s = src;
        if (src_stride == SSD1681_ROW_BYTES && x_start == 0) {
            /* Full-width aligned frame: the buffer layout IS the plane. */
            memcpy(&dst[(size_t)y_start * SSD1681_ROW_BYTES], src,
                   SSD1681_ROW_BYTES * (size_t)h);
        } else {
            for (int y = y_start; y < y_end; y++, s += src_stride) {
                memcpy(native_addr(dst, x_start, y), s, src_stride);
            }
        }
    } else {
        for (int y = y_start; y < y_end; y++) {
            for (int x = x_start; x < x_end; x++) {
                int sx = x - x_start;
                int sy = y - y_start;
                uint8_t bit = (src[sy * ((w + 7) / 8) + (sx >> 3)] >> (7 - (sx & 7))) & 1;
                native_set(dst, x, y, bit != 0);
            }
        }
    }

    ESP_GOTO_ON_ERROR(ssd1681_upload_planes(p), out, TAG, "upload planes");
out:
    xSemaphoreGiveRecursive(p->lock);
    return ret;
}

static esp_err_t panel_ssd1681_invert_color(esp_lcd_panel_t *panel, bool invert)
{
    ssd1681_panel_t *p = __containerof(panel, ssd1681_panel_t, base);
    esp_err_t ret = ESP_OK;
    xSemaphoreTakeRecursive(p->lock, portMAX_DELAY);
    if (p->busy || p->sleeping) {
        /* The controller drops register writes while a waveform runs and
         * the interface is dead in deep sleep: applying the change would
         * desync the shadow from the real 0x21. Call it again once the
         * refresh finished; 0x21 only takes effect on the next sequence
         * anyway. */
        ESP_LOGE(TAG, "cannot change inversion while %s", p->sleeping ? "asleep" : "refreshing");
        ret = ESP_ERR_INVALID_STATE;
        goto out;
    }
    const ssd1681_update_ctrl1_reg_t opt = invert
    ? (ssd1681_update_ctrl1_reg_t) {
        .red = SSD1681_RAM_CONTENT_INVERSE, .bw = SSD1681_RAM_CONTENT_INVERSE
    }
: (ssd1681_update_ctrl1_reg_t) {
        .red = SSD1681_RAM_CONTENT_NORMAL, .bw = SSD1681_RAM_CONTENT_NORMAL
    };
    ret = esp_lcd_panel_io_tx_param(p->io, SSD1681_CMD_DISP_UPDATE_CTRL1, &opt.val, 1);
    if (ret == ESP_OK && invert != p->inverted) {
        p->inverted = invert;
        p->needs_full = true;
    }
out:
    xSemaphoreGiveRecursive(p->lock);
    return ret;
}

static esp_err_t panel_ssd1681_mirror(esp_lcd_panel_t *panel, bool mirror_x, bool mirror_y)
{
    /* X mirroring cannot be done by the controller: a RAM byte is a fixed
     * horizontal group of 8 pixels, so at best whole bytes could be
     * reversed (data entry X decrement) while the pixels inside each byte
     * stayed in place. Rotate in the rendering library instead. */
    ESP_RETURN_ON_FALSE(!mirror_x, ESP_ERR_NOT_SUPPORTED, TAG,
                        "X mirroring is not supported by the controller; rotate in the rendering library instead");
    ssd1681_panel_t *p = __containerof(panel, ssd1681_panel_t, base);
    esp_err_t ret = ESP_OK;
    xSemaphoreTakeRecursive(p->lock, portMAX_DELAY);
    if (p->busy || p->sleeping) {
        ESP_LOGE(TAG, "panel busy or asleep");
        ret = ESP_ERR_INVALID_STATE;
        goto out;
    }
    p->mirror_y = mirror_y;
    /* Takes effect at the next refresh. The mode-2 comparison happens in
     * RAM space, so the ping-pong reference stays consistent. */
    ret = ssd1681_write_driver_output(p);
out:
    xSemaphoreGiveRecursive(p->lock);
    return ret;
}

static esp_err_t panel_ssd1681_swap_xy(esp_lcd_panel_t *panel, bool swap_axes)
{
    ESP_RETURN_ON_FALSE(!swap_axes, ESP_ERR_NOT_SUPPORTED, TAG,
                        "hardware axis swap is not supported; rotate in LVGL instead");
    return ESP_OK;
}

static esp_err_t panel_ssd1681_set_gap(esp_lcd_panel_t *panel, int x_gap, int y_gap)
{
    ESP_RETURN_ON_FALSE(x_gap == 0 && y_gap == 0, ESP_ERR_NOT_SUPPORTED, TAG, "gaps are not supported");
    return ESP_OK;
}

static esp_err_t panel_ssd1681_disp_on_off(esp_lcd_panel_t *panel, bool on_off)
{
    ssd1681_panel_t *p = __containerof(panel, ssd1681_panel_t, base);
    esp_err_t ret = ESP_OK;
    xSemaphoreTakeRecursive(p->lock, portMAX_DELAY);
    if (on_off) {
        if (p->sleeping) {
            /* Datasheet: deep sleep can only be exited with a hardware reset. */
            if (p->reset_gpio_num < 0) {
                ESP_LOGE(TAG, "waking from deep sleep requires a reset GPIO");
                ret = ESP_ERR_NOT_SUPPORTED;
                goto out;
            }
            ESP_GOTO_ON_ERROR(panel_ssd1681_reset(panel), out, TAG, "wake reset");
            ESP_GOTO_ON_ERROR(panel_ssd1681_init(panel), out, TAG, "re-init");
        }
        /* Awake: the OTP waveform is loaded by every FULL refresh (0xF7). */
    } else {
        if (p->busy) {
            ESP_LOGE(TAG, "cannot sleep while refreshing");
            ret = ESP_ERR_INVALID_STATE;
            goto out;
        }
        /* Deep Sleep Mode 1 keeps RAM, turns the DC/DC off (~1 uA) and drives
         * BUSY high. Waking requires a hardware reset followed by init();
         * callers must re-send their frame afterwards. */
        p->sleeping = true;
        p->analog_on = false;
        ret = esp_lcd_panel_io_tx_param(p->io, SSD1681_CMD_SLEEP,
        (uint8_t[]) {
            SSD1681_PARAM_SLEEP_MODE_1
        }, 1);
    }
out:
    xSemaphoreGiveRecursive(p->lock);
    return ret;
}
