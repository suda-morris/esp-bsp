/*
 * E-paper employee badge: LVGL 9 + SSD1681, no touch input.
 *
 * The scenario is matched to the physics of e-paper: the image is bistable
 * and refreshes are expensive (mono: 0.6 s partial with the vendor LUT /
 * 4-5 s full; tri-color: ~20 s full), so the badge refreshes only when the
 * CONTENT moved. A timer checks the clock every 10 minutes; the mood avatar
 * follows a deterministic office-day schedule and the workday bar advances
 * one visible step per check. Between renders the glass keeps the image
 * with zero power - which is the whole point of a badge that sits on a desk.
 *
 * File layout:
 * - lvgl_port.c   LVGL plumbing: display, tick source, flush, async
 *                 completion. Reusable in any other application.
 * - demo_ui.c     The badge screen (identity block, mood icons, progress),
 *                 replaceable by any other screen content.
 * - this file     Hardware bring-up and the check-10-min/render-on-change loop.
 *
 * The badge runs on a SIMULATED clock (this is a demo, not an attendance
 * system): every 5 minutes of real time advances the display by one
 * simulated hour, starting at 09:30 and wrapping back after the 19:30
 * off-duty moon. No SNTP, no RTC - the office-day story plays on a loop.
 * For a real badge, replace the simulator with time()/SNTP and the same
 * demo_ui_update() consumes it unchanged.
 *
 * SPDX-License-Identifier: CC0-1.0
 */
#include <time.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "driver/temperature_sensor.h"

#include "esp_lcd_panel_ssd1681.h"
#include "lvgl_port.h"
#include "demo_ui.h"

#define TAG "badge"

#define EPD_HOST       SPI2_HOST
#define PIN_SCLK       6
#define PIN_MOSI       7
#define PIN_DC         9
#define PIN_RST        4
#define PIN_CS         10
#define PIN_BUSY       18

#define EPD_WIDTH      200
#define EPD_HEIGHT     200
#define EPD_PIXEL_CLOCK (20 * 1000 * 1000)

/* Demo cadence: one simulated hour per 5 real minutes, looping forever.
 * demo_ui_update() still decides whether the content actually moved; with
 * the simulator it moves every tick, so every tick is one partial refresh
 * (and one FULL every 6, to clear the ghosting). */
#define UPDATE_PERIOD_MS (5 * 60 * 1000)

#define SIM_START_MIN (9 * 60 + 30)   /* 09:30, the badge rings in */
#define SIM_END_MIN   (19 * 60 + 30)  /* 19:30, one off-duty beat... */
#define SIM_STEP_MIN  60              /* ...each tick advances one hour */

/* Drive PARTIAL refresh with the Waveshare vendor waveform table
 * (lut_waveshare_154.h) instead of the panel's own OTP, selected with
 * menuconfig ("E-paper badge"). A custom LUT is not temperature
 * compensated; MONO panels only (a tri-color panel always runs FULL). */
#if defined(CONFIG_EXAMPLE_EPD_CUSTOM_PARTIAL_LUT) || defined(CONFIG_EXAMPLE_EPD_CUSTOM_FULL_LUT)
#include "lut_waveshare_154.h"
#endif

/* Refresh budget: one full flash after every 6 partial updates (~1 h of
 * badge life). The driver also forces the first refresh after init to be
 * FULL. */
#define PARTIAL_REFRESH_LIMIT 6

/* The main loop calls this after the BUSY interrupt; the panel is already
 * idle, it only has to power down the charge pump (~20 ms of BUSY). */
#define POWER_DOWN_TIMEOUT_MS 200

static esp_lcd_panel_handle_t g_panel;
static temperature_sensor_handle_t g_tsens;

/* Read the ESP on-chip sensor: the app-side temperature source. The first
 * esp_lcd_ssd1681_set_temperature() call switches the controller's
 * temperature source from its internal sensor to the injected value, so
 * the OTP slot selection follows this reading (~+/-2 C, well within an OTP
 * slot width). */
static int16_t read_mcu_celsius(void)
{
    ESP_ERROR_CHECK(temperature_sensor_enable(g_tsens));
    float c = 0;
    ESP_ERROR_CHECK(temperature_sensor_get_celsius(g_tsens, &c));
    ESP_ERROR_CHECK(temperature_sensor_disable(g_tsens));
    return (int16_t)(c < 0 ? c - 0.5f : c + 0.5f);
}

/* ---------------------------------------------------------------------------
 * Content: one deliberate refresh per 10 minutes at most
 * ------------------------------------------------------------------------- */

static void update_badge(lv_timer_t *timer)
{
    /* Simulated workday clock: fixed weekday, so the OFF weekends of the
     * real schedule never interrupt the demo loop. */
    static int sim_min = SIM_START_MIN;
    struct tm t = {0};
    t.tm_year = 2024 - 1900;
    t.tm_mon = 0;
    t.tm_mday = 1;
    t.tm_wday = 3;   /* Monday-ish forever */
    t.tm_hour = sim_min / 60;
    t.tm_min = sim_min % 60;

    const bool moved = demo_ui_update(&t);
    sim_min += SIM_STEP_MIN;
    if (sim_min >= SIM_END_MIN) {
        sim_min = SIM_START_MIN;
    }

    if (!moved) {
        /* Nothing moved: the e-paper keeps the badge image with zero power
         * and we skip the render - and the expensive waveform - entirely. */
        ESP_LOGI(TAG, "nothing changed, keeping the bistable image");
        return;
    }

    /* Temperature is app policy: read the source of choice and inject it
     * before the refresh, so the OTP slot selection follows it. */
    const int16_t celsius = read_mcu_celsius();
    ESP_ERROR_CHECK(esp_lcd_ssd1681_set_temperature(g_panel, celsius));

    /* Always ask for PARTIAL; the driver downgrades to FULL when the glass
     * state is unknown (first refresh) or the partial-refresh budget is
     * exhausted. If the previous waveform is somehow still running, LVGL
     * blocks inside this call in flush_wait_cb until the panel is idle. */
    lvgl_port_render_now();
    ESP_LOGI(TAG, "badge shows %02d:%02d simulated (MCU %d C)", t.tm_hour, t.tm_min, celsius);
    (void)timer;
}

/* ---------------------------------------------------------------------------
 * Hardware init
 * ------------------------------------------------------------------------- */

static void init_panel(void)
{
    ESP_ERROR_CHECK(spi_bus_initialize(EPD_HOST, &(spi_bus_config_t) {
        .sclk_io_num = PIN_SCLK,
        .mosi_io_num = PIN_MOSI,
        .miso_io_num = -1,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = EPD_WIDTH * EPD_HEIGHT * 2,
    }, SPI_DMA_CH_AUTO));

    esp_lcd_panel_io_handle_t io = NULL;
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)EPD_HOST, &(esp_lcd_panel_io_spi_config_t) {
        .dc_gpio_num = PIN_DC,
        .cs_gpio_num = PIN_CS,
        .pclk_hz = EPD_PIXEL_CLOCK,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
        .trans_queue_depth = 8,
    }, &io));

    esp_lcd_ssd1681_config_t panel_cfg = {
        .busy_gpio_num = PIN_BUSY,
        .type = EPD_PANEL_TYPE,
#if defined(CONFIG_EXAMPLE_EPD_CUSTOM_PARTIAL_LUT)
        .partial_lut = lut_waveshare_154_partial,
#else
        .partial_lut = NULL,   /* PARTIAL uses the OTP Mode-2 waveform */
#endif
#if defined(CONFIG_EXAMPLE_EPD_CUSTOM_FULL_LUT)
        .full_lut = lut_waveshare_154_full,
#else
        .full_lut = NULL,      /* FULL uses the OTP Mode-1 waveform */
#endif
        .partial_refresh_limit = PARTIAL_REFRESH_LIMIT,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_ssd1681(io, &(esp_lcd_panel_dev_config_t) {
        .reset_gpio_num = PIN_RST,
        .vendor_config = &panel_cfg,
    }, &g_panel));

    ESP_ERROR_CHECK(esp_lcd_panel_reset(g_panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(g_panel));
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(g_panel, true));
}

void app_main(void)
{
    gpio_install_isr_service(0);
    /* On-chip temperature sensor, used as the host-side temperature source
     * for the OTP waveform slot selection. The measurement range must cover
     * the expected ambient; adjust to the chip in use. */
    const temperature_sensor_config_t tsens_cfg = TEMPERATURE_SENSOR_CONFIG_DEFAULT(-10, 60);
    ESP_ERROR_CHECK(temperature_sensor_install(&tsens_cfg, &g_tsens));

    init_panel();
    lvgl_port_init(g_panel);
    /* The single accent color of the layout: red on a tri-color panel,
     * plain black everywhere else (the badge classifies pure red). */
    demo_ui_build(EPD_PANEL_TYPE == SSD1681_PANEL_TRICOLOR
                  ? lv_color_make(0xff, 0x00, 0x00) : lv_color_black());

    /* First render: the driver forces the glass-defining FULL refresh. */
    update_badge(NULL);

    /* Afterwards the display repaints only when the clock actually moved
     * the content (a 10-minute check), never at LVGL's default 30/60 Hz. */
    lv_timer_create(update_badge, UPDATE_PERIOD_MS, NULL);

    while (1) {
        lv_timer_handler();
        if (lvgl_port_take_refresh_done()) {
            /* The waveform just finished: confirm the idle state and power
             * down the charge pump that the partial sequence (0xFC) left on.
             * The BUSY ISR cannot send the SPI power-down itself. */
            esp_err_t err = esp_lcd_ssd1681_wait_busy(g_panel, POWER_DOWN_TIMEOUT_MS);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "power-down failed: %s", esp_err_to_name(err));
            } else {
                ESP_LOGI(TAG, "badge retained with no power");
            }
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}
