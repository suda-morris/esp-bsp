/*
 * LVGL 9 port for the SSD1681 e-paper panel: display creation, tick
 * source, buffer management, flush and the asynchronous completion
 * plumbing. Everything LVGL-specific lives here so the main file only
 * deals with content and hardware bring-up, and the port can be lifted
 * into any other application as-is.
 *
 * Refresh model (matched to the physics of e-paper):
 * - One screen-sized buffer in FULL render mode: LVGL renders on demand
 *   (lv_refr_now() from the application), never at its default 30/60 Hz.
 * - flush_cb pushes the frame to the controller RAM and starts the
 *   waveform, then returns WITHOUT lv_display_flush_ready(); the flush is
 *   pending and the CPU stays free while the waveform drives the glass.
 * - flush_wait_cb runs from the render path only when the NEXT flush
 *   needs the display and the previous one is still pending; it blocks in
 *   esp_lcd_ssd1681_wait_busy() which yields (vTaskDelay), so other tasks
 *   keep running. LVGL clears the flushing flag when it returns.
 * - The BUSY interrupt gives a semaphore that the application's main
 *   loop consumes to power the charge pump down in task context (the ISR
 *   cannot send SPI).
 *
 * SPDX-License-Identifier: CC0-1.0
 */
#include <assert.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_lcd_panel_ops.h"
#include "lvgl.h"

#include "esp_lcd_panel_ssd1681.h"
#include "lvgl_port.h"

#define TAG "lvgl_port"

#define EPD_WIDTH      200
#define EPD_HEIGHT     200

/* Waveform timeouts: mono FULL ~5 s at room temperature / partial 0.6 s
 * with the vendor LUT; tri-color FULL ~20 s. Leave headroom for cold OTP
 * slots - a timeout marks the glass state unknown and forces a FULL refresh. */
#define REFRESH_TIMEOUT_MS (EPD_PANEL_TYPE == SSD1681_PANEL_TRICOLOR ? 40000 : 10000)

static lv_display_t *s_disp;
static esp_lcd_panel_handle_t s_panel;
/* Given by the BUSY ISR when the waveform finishes; the main loop consumes
 * it to run the task-context power-down sequence. */
static SemaphoreHandle_t s_refresh_done;

#if defined(CONFIG_EXAMPLE_EPD_PANEL_TRICOLOR)
/* Native-format planes for the tri-color panel (the driver takes hardware
 * format only and knows nothing about LVGL; turning an RGB565 frame into
 * the two planes is this port's job). */
static uint8_t s_bw_plane[EPD_WIDTH * EPD_HEIGHT / 8];
static uint8_t s_red_plane[EPD_WIDTH * EPD_HEIGHT / 8];

/* Classify an LVGL RGB565 frame into the two native planes:
 * clearly red -> RED plane (LUT2), darker than ~50% gray -> black (LUT0),
 * otherwise white (LUT1). Pure black/white/red styles map cleanly; the
 * port keeps anti-aliasing off so edges do not blend to in-between colors. */
static void rgb565_to_planes(const uint8_t *rgb565, uint8_t *bw, uint8_t *red)
{
    const size_t stride = EPD_WIDTH / 8;
    for (int y = 0; y < EPD_HEIGHT; y++) {
        for (int x = 0; x < EPD_WIDTH; x += 8) {
            uint8_t bw_byte = 0;
            uint8_t red_byte = 0;
            for (int b = 0; b < 8; b++) {
                /* assemble little-endian RGB565 without alignment requirements */
                const uint8_t *px = rgb565 + ((size_t)y * EPD_WIDTH + x + b) * 2;
                const int r = (px[1] >> 3) & 0x1f;
                const int g = ((px[1] & 0x07) << 3) | (px[0] >> 5);
                const int bl = px[0] & 0x1f;
                const bool is_red = (r > bl + 6) && (r > g);
                const bool is_white = !is_red && (r + 2 * g + bl) >= 96;
                bw_byte |= (uint8_t)is_white << (7 - b);
                red_byte |= (uint8_t)is_red << (7 - b);
            }
            bw[y * stride + (x >> 3)] = bw_byte;
            red[y * stride + (x >> 3)] = red_byte;
        }
    }
}
#endif

static bool IRAM_ATTR refresh_done_cb(esp_lcd_panel_handle_t panel, const void *edata, void *ctx)
{
    BaseType_t wake = pdFALSE;
    (void)panel;
    (void)edata;
    (void)ctx;
    xSemaphoreGiveFromISR(s_refresh_done, &wake);
    return wake == pdTRUE;
}

static void flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map)
{
    (void)area;  /* FULL render mode always flushes the whole screen */
    /* MONO: LVGL's I1 rows (after the 8-byte palette header) are exactly the
     * panel's native BW plane: 1 bit/pixel, MSB first, 1 = white. No
     * conversion, the buffer is passed through as-is.
     * TRICOLOR: LVGL renders RGB565 (its software renderer supports only I1
     * among indexed formats); the frame is classified into the two native
     * planes here and each is pushed through the standard draw_bitmap()
     * after selecting its RAM plane. */
    esp_err_t err;
#if defined(CONFIG_EXAMPLE_EPD_PANEL_TRICOLOR)
    rgb565_to_planes(px_map, s_bw_plane, s_red_plane);
    esp_lcd_ssd1681_set_bitmap_plane(s_panel, SSD1681_BITMAP_PLANE_BW);
    err = esp_lcd_panel_draw_bitmap(s_panel, 0, 0, EPD_WIDTH, EPD_HEIGHT, s_bw_plane);
    if (err == ESP_OK) {
        esp_lcd_ssd1681_set_bitmap_plane(s_panel, SSD1681_BITMAP_PLANE_RED);
        err = esp_lcd_panel_draw_bitmap(s_panel, 0, 0, EPD_WIDTH, EPD_HEIGHT, s_red_plane);
    }
#else
    const uint8_t *bits = px_map + 8;  /* skip the 8-byte I1 palette header */
    err = esp_lcd_panel_draw_bitmap(s_panel, 0, 0, EPD_WIDTH, EPD_HEIGHT, bits);
#endif
    if (err == ESP_OK) {
        /* Start the waveform and return immediately. Do NOT call
         * lv_display_flush_ready() here: the flush is pending until
         * flush_wait_cb runs. */
        err = esp_lcd_ssd1681_refresh_screen(s_panel, SSD1681_REFRESH_PARTIAL);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "starting the refresh failed: %s", esp_err_to_name(err));
        lv_display_flush_ready(disp);
    }
}

/* Called by LVGL from the render path, only when the next flush needs the
 * display and the previous one is still pending. Blocking here is safe:
 * esp_lcd_ssd1681_wait_busy() polls with vTaskDelay and yields, so other
 * tasks keep running. If the refresh has long finished (the main loop
 * already powered the panel down) it returns immediately. */
static void flush_wait_cb(lv_display_t *disp)
{
    esp_err_t err = esp_lcd_ssd1681_wait_busy(s_panel, REFRESH_TIMEOUT_MS);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "waveform did not finish: %s", esp_err_to_name(err));
        /* The driver marked the panel state unknown; the next refresh will
         * be a FULL one. Nothing else to do, LVGL clears the flushing flag. */
    }
}

/* Milliseconds since boot, from the 64-bit esp_timer: LVGL's tick source. */
static uint32_t lv_tick_from_esp_timer(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

void lvgl_port_init(esp_lcd_panel_handle_t panel)
{
    s_panel = panel;
    s_refresh_done = xSemaphoreCreateBinary();
    assert(s_refresh_done);

    /* The BUSY interrupt is the completion signal of the asynchronous
     * flush; the application polls the semaphore in its main loop. */
    esp_lcd_ssd1681_event_callbacks_t cbs = {
        .on_refresh_done = refresh_done_cb,
    };
    ESP_ERROR_CHECK(esp_lcd_ssd1681_register_event_callbacks(s_panel, &cbs, NULL));

    lv_init();
    /* LVGL 9 takes the system tick from a callback. Without one the tick
     * stays at zero: lv_timer_handler() never finds a due timer and no
     * on-demand lv_timer would ever fire. The FreeRTOS tick cannot be used
     * directly (it wraps after ~49 days in ms); the 64-bit esp_timer is
     * the standard source. */
    lv_tick_set_cb(lv_tick_from_esp_timer);

    /* One screen-sized buffer, FULL render mode.
     * MONO: LVGL I1, 1 bit/pixel; the first 8 bytes of the buffer are the
     * palette [black, white] which LVGL uses to map style colors to indices.
     * TRICOLOR: LVGL RGB565 (the software renderer supports only I1 among
     * the indexed formats, so 2bpp indexed cannot be rendered). */
    const bool tri =
#if defined(CONFIG_EXAMPLE_EPD_PANEL_TRICOLOR)
    true
#else
    false
#endif
    ;
    const uint32_t buf_size = tri ? EPD_WIDTH * EPD_HEIGHT * 2
                              : 8 + EPD_WIDTH * EPD_HEIGHT / 8;
    uint8_t *buf = heap_caps_calloc(1, buf_size, MALLOC_CAP_DMA);
    assert(buf);
    if (!tri) {
        ((uint32_t *)buf)[0] = 0xff000000;  /* black */
        ((uint32_t *)buf)[1] = 0xffffffff;  /* white */
    }

    s_disp = lv_display_create(EPD_WIDTH, EPD_HEIGHT);
    lv_display_set_color_format(s_disp, tri ? LV_COLOR_FORMAT_RGB565 : LV_COLOR_FORMAT_I1);
    lv_display_set_buffers(s_disp, buf, NULL, buf_size, LV_DISPLAY_RENDER_MODE_FULL);
    lv_display_set_flush_cb(s_disp, flush_cb);
    lv_display_set_flush_wait_cb(s_disp, flush_wait_cb);
    /* Anti-aliased edges would blend to intermediate colors that end up
     * quantized by the palette/index classification; e-paper prefers
     * crisp 1-bit edges. */
    lv_display_set_antialiasing(s_disp, false);

    /* Pause the periodic refresh timer so LVGL does not redraw at 30 Hz.
     * Do not delete it: lv_refr_now() is a no-op without a refresh timer. */
    lv_timer_pause(lv_display_get_refr_timer(s_disp));
}

bool lvgl_port_take_refresh_done(void)
{
    return xSemaphoreTake(s_refresh_done, 0) == pdTRUE;
}

void lvgl_port_render_now(void)
{
    lv_refr_now(s_disp);
}
