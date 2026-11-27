/*
 * LVGL 9 port for the SSD1681 e-paper panel, see lvgl_port.c.
 *
 * SPDX-License-Identifier: CC0-1.0
 */
#pragma once

#include <stdbool.h>

#include "esp_lcd_panel_ssd1681.h"
#include "esp_lcd_panel_ops.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Panel type is a Kconfig option (menuconfig -> "E-paper badge");
 * it selects the LVGL color format and the flush conversion. */
#if defined(CONFIG_EXAMPLE_EPD_PANEL_TRICOLOR)
#define EPD_PANEL_TYPE     SSD1681_PANEL_TRICOLOR
#else
#define EPD_PANEL_TYPE     SSD1681_PANEL_MONO
#endif

/**
 * @brief Create the LVGL display for the panel and wire the refresh
 *
 * Registers the BUSY-interrupt callback, sets the tick source from the
 * 64-bit esp_timer, allocates the screen-sized buffer in the format the
 * panel needs, installs flush_cb/flush_wait_cb and pauses LVGL's periodic
 * refresh timer (rendering happens on demand through
 * lvgl_port_render_now()).
 *
 * @param panel  an initialized SSD1681 panel
 */
void lvgl_port_init(esp_lcd_panel_handle_t panel);

/**
 * @brief Render the invalidated areas of the screen synchronously
 *
 * Renders through LVGL, pushes the frame and starts the waveform. The call
 * returns once the flush has been handed off (the waveform itself keeps
 * running); if the previous waveform is still pending, LVGL blocks inside
 * in flush_wait_cb until the panel is idle.
 */
void lvgl_port_render_now(void);

/**
 * @brief Non-blocking check whether a waveform has just finished
 *
 * Call this from the application's main loop; when it returns true the
 * panel is idle and the charge pump can be powered down through
 * esp_lcd_ssd1681_wait_busy() (the ISR cannot send SPI itself).
 */
bool lvgl_port_take_refresh_done(void);

#ifdef __cplusplus
}
#endif
