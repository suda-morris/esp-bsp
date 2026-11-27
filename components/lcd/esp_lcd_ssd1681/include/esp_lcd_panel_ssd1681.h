/*
 * SPDX-FileCopyrightText: 2023-2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "esp_lcd_panel_dev.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SSD1681_LUT_SIZE 159  /**< Bytes of one SSD1681 waveform setting */

/**
 * @brief E-paper refresh mode
 *
 * Both modes use waveforms from the panel's own OTP unless a custom
 * waveform is loaded for the mode (see full_lut / partial_lut); the OTP
 * selection follows the measured temperature:
 * - FULL runs Display Mode 1: every pixel is driven through the complete
 *   flash/anti-ghost waveform. High contrast, visible flashing, 1-5 s on
 *   a mono panel, ~20 s on a black/red/white panel. Sequence 0xF7 with the
 *   OTP mode-1 waveform, or 0xC7 with the custom full_lut.
 * - PARTIAL runs Display Mode 2: the controller compares RAM 0x24 (new
 *   frame) with 0x26 (previous frame) and only drives changed pixels. What
 *   that drive looks like is entirely up to the mode-2 waveform: a minimal
 *   custom LUT updates in ~0.6 s with no flashing but accumulates a faint
 *   ghost, while the OTP mode-2 waveform of some batches behaves like a
 *   full refresh - same duration, and it drives unchanged pixels too
 *   (some panels of this family behave that way, see the README). Sequence
 *   0xFC with the OTP mode-2 waveform, or 0xCF with the custom
 *   partial_lut. The driver forces a FULL refresh after @ref
 *   partial_refresh_limit partial refreshes to restore the DC balance of
 *   the e-paper film.
 */
typedef enum {
    SSD1681_REFRESH_FULL = 0,  /**< Display Mode 1: every pixel receives the waveform */
    SSD1681_REFRESH_PARTIAL,   /**< Display Mode 2: only pixels differing from the reference plane receive the waveform */
} esp_lcd_ssd1681_refresh_mode_t;

/**
 * @brief Panel color type; also selects the native frame format
 *
 * The driver is agnostic of the graphics library in use: it accepts frames
 * in the controller's native format only and never converts from a UI
 * library's pixel format. The native format of a 200x200 SSD1681 frame is
 * one or two bit planes, rows from top to bottom, 8 pixels per byte with
 * the MSB as the leftmost pixel, 25 bytes per row:
 *
 * - MONO: one plane, 1 bit per pixel, bit 1 = white. Passed to
 *   esp_lcd_panel_draw_bitmap() (partial areas allowed). FULL and PARTIAL
 *   refresh are supported. The PARTIAL reference plane (RAM 0x26) is maintained
 *   by the controller itself through its "RAM Ping-Pong" function (register
 *   0x37, F[6]; every partial refresh promotes the displayed frame to the next
 *   reference), so only RAM 0x24 is ever uploaded. The driver re-syncs the
 *   reference once at the first draw after init/reset and after every FULL
 *   refresh or timeout: Display Mode 1 does not update it (datasheet:
 *   "the RAM Ping-Pong function is not supported for Display Mode 1").
 * - TRICOLOR: two planes, the BW plane (bit 1 = white, bit 0 = black) and
 *   the @ref SSD1681_BITMAP_PLANE_RED plane (bit 1 = red). Select the target
 *   plane with esp_lcd_ssd1681_set_bitmap_plane() before each
 *   esp_lcd_panel_draw_bitmap() call; a full tri-color frame is two
 *   draw_bitmap() calls, one per plane. A pixel is red when its
 *   @ref SSD1681_BITMAP_PLANE_RED bit is set, otherwise white when its BW bit
 *   is set, otherwise black. RAM 0x26 is occupied by the
 *   @ref SSD1681_BITMAP_PLANE_RED plane, so there is no room for a reference
 *   frame: PARTIAL is not possible, a PARTIAL request is downgraded to FULL
 *   (with a warning).
 */
typedef enum {
    /** Black/white panel, one native BW plane, FULL + PARTIAL */
    SSD1681_PANEL_MONO = 0,
    /** Black/red/white panel, native BW + @ref SSD1681_BITMAP_PLANE_RED planes, FULL only */
    SSD1681_PANEL_TRICOLOR,
} esp_lcd_ssd1681_panel_type_t;

/**
 * @brief RAM plane written by draw_bitmap(), see esp_lcd_ssd1681_set_bitmap_plane()
 */
typedef enum {
    SSD1681_BITMAP_PLANE_BW = 0, /**< Black/white plane (RAM 0x24), bit 1 = white; all panel types */
    SSD1681_BITMAP_PLANE_RED,    /**< Red plane (RAM 0x26), bit 1 = red; TRICOLOR only */
} esp_lcd_ssd1681_bitmap_plane_t;

/**
 * @brief Additional configuration for the SSD1681 panel
 *
 * Pass as `esp_lcd_panel_dev_config_t::vendor_config`.
 *
 * @note The driver targets the 200x200 members of the SSD1681 family
 *       (Waveshare 1.54" V2, Good Display GDEH0154D67, ...). The geometry is
 *       deliberate, not a limitation to configure away: RAM windows, plane
 *       sizes and the gate scan all assume 200x200, so a panel of another
 *       resolution needs its own driver, not this one with tweaked fields.
 */
typedef struct {
    int busy_gpio_num;       /**< BUSY input pin, required */
    /**
     * @brief BUSY polarity of the module (its BO strap), false by default
     *
     * false: BUSY is active-high (idle low), as on the Waveshare 1.54" V2.
     * true:  BUSY is active-low (idle high); some SSD1681-based modules are
     * strapped that way. The driver derives the idle pull and the
     * end-of-refresh interrupt edge from this flag. In deep sleep BUSY is
     * held at its active level either way, so esp_lcd_ssd1681_wait_busy()
     * refuses to run while asleep.
     */
    bool busy_low_active;
    esp_lcd_ssd1681_panel_type_t type;  /**< Panel color type; selects the framebuffer format and plane layout */
    /**
     * @brief Custom partial-refresh waveform, 159 bytes (SSD1681_LUT_SIZE), or NULL
     *
     * NULL runs PARTIAL with the OTP Mode-2 waveform (sequence 0xFC):
     * temperature compensated and factory-matched. Caveat: some panels of
     * this family hold a full-style waveform in their OTP Mode-2 slot -
     * 0xFC then costs a full refresh and visibly flashes even when nothing
     * changed (measure your panel; see the README). A vendor *differential*
     * (mode-2) table here is the fast, flash-free partial path: it is
     * written to the waveform registers and displayed with sequence 0xCF,
     * which never reloads the temperature - custom waveforms are NOT
     * temperature compensated and are panel- and batch-specific. Display
     * mode 2 selects LUTs by the (old, new) pixel pair, so a full-style
     * table here produces wrong content, not just wrong speed; custom
     * full-style tables belong in full_lut. Obtain tables from the panel
     * vendor (or GxEPD2/epdiy) rather than inventing one. The pointer must
     * remain valid while the panel is in use. MONO panels only.
     */
    const uint8_t *partial_lut;
    /**
     * @brief Custom full-refresh waveform, 159 bytes (SSD1681_LUT_SIZE), or NULL
     *
     * NULL (recommended) makes FULL refresh use the OTP Mode-1 waveform
     * via display sequence 0xF7 (temperature compensated). A non-NULL
     * table is written to the waveform registers and displayed with
     * sequence 0xC7 (display mode 1 with the current LUT, no temperature
     * reload). Load a *mode-1* waveform here - one that drives every pixel
     * by its new data only; a differential/partial waveform produces wrong
     * content in display mode 1. The pointer must remain valid while the
     * panel is in use. MONO panels only.
     */
    const uint8_t *full_lut;
    /**
     * @brief Force a FULL refresh after N consecutive partial refreshes
     *
     * Mode-2 refreshes only drive changed pixels, so both DC balance and
     * contrast degrade over long partial-only chains; a periodic FULL
     * re-homes the film. How fast the degradation happens depends on what
     * the partial waveform actually drives: a minimal one-pulse custom LUT
     * ghosts within a handful of refreshes, while the OTP mode-2 waveform
     * of some batches is nearly as long as the full one and tolerates much
     * longer chains. The value is the literal budget: 0 means no partial
     * refresh at all (every request runs as FULL), N means N partial refreshes
     * followed by a forced FULL. Zero-initialized configs are therefore the
     * conservative choice, and applications opt into PARTIAL by setting N.
     */
    uint8_t partial_refresh_limit;
} esp_lcd_ssd1681_config_t;

/**
 * @brief Result data delivered to the refresh-done callback
 *
 * The mode is what the driver ACTUALLY executed, which may differ from what
 * esp_lcd_ssd1681_refresh_screen() requested: PARTIAL is silently downgraded
 * to FULL on the first refresh after init/reset/wake, when the
 * partial-refresh budget ran out, and on tri-color panels. Applications
 * that ration the film's refresh budget (or log the true refresh cost)
 * should account for the mode from this event, not from their request.
 */
typedef struct {
    esp_lcd_ssd1681_refresh_mode_t mode;  /**< Mode actually executed by the panel */
} esp_lcd_ssd1681_refresh_info_t;

/**
 * @brief Callback invoked when the BUSY pin signals the end of a refresh
 *
 * Runs in ISR context on the GPIO ISR. Keep it short, no blocking calls.
 *
 * @param edata Pointer to a transient @ref esp_lcd_ssd1681_refresh_info_t
 *              describing the refresh that just finished; valid only for the
 *              duration of the callback.
 *
 * After a partial refresh the analog section is still powered (sequence 0xFC);
 * call esp_lcd_ssd1681_wait_busy() once afterwards so the driver can power it
 * down, or enter deep sleep with esp_lcd_panel_disp_on_off(panel, false).
 */
typedef bool (*esp_lcd_ssd1681_refresh_done_cb_t)(esp_lcd_panel_handle_t panel, const void *edata, void *user_data);

typedef struct {
    esp_lcd_ssd1681_refresh_done_cb_t on_refresh_done;  /**< Refresh-done callback, NULL to unregister */
} esp_lcd_ssd1681_event_callbacks_t;

/**
 * @brief Create an SSD1681 e-paper panel
 *
 * @note gpio_install_isr_service() must be called first.
 */
esp_err_t esp_lcd_new_panel_ssd1681(const esp_lcd_panel_io_handle_t io,
                                    const esp_lcd_panel_dev_config_t *panel_dev_config,
                                    esp_lcd_panel_handle_t *ret_panel);

/**
 * @brief Send the cached frame to the panel and start a waveform
 *
 * Unlike a TFT, this only submits the command; the display keeps refreshing
 * for hundreds of milliseconds to seconds after the call returns. Block with
 * esp_lcd_ssd1681_wait_busy() or use the refresh-done callback before
 * touching the panel again.
 *
 * The first refresh after init/reset/wake is always executed as FULL: the
 * image held on the glass (bistable) is unknown to the controller RAM at
 * that point, so a differential refresh would leave stale pixels.
 */
esp_err_t esp_lcd_ssd1681_refresh_screen(esp_lcd_panel_handle_t panel, esp_lcd_ssd1681_refresh_mode_t mode);

/**
 * @brief Select the RAM plane written by the following draw_bitmap() calls
 *
 * draw_bitmap() is the single upload path of this driver, kept compatible
 * with generic esp_lcd consumers (which write the BW plane by default). A
 * tri-color frame consists of two planes and is pushed with two calls:
 *
 * @code
 * esp_lcd_ssd1681_set_bitmap_plane(panel, SSD1681_BITMAP_PLANE_BW);
 * esp_lcd_panel_draw_bitmap(panel, 0, 0, 200, 200, bw_bits);
 * esp_lcd_ssd1681_set_bitmap_plane(panel, SSD1681_BITMAP_PLANE_RED);
 * esp_lcd_panel_draw_bitmap(panel, 0, 0, 200, 200, red_bits);
 * esp_lcd_ssd1681_refresh_screen(panel, SSD1681_REFRESH_FULL);
 * @endcode
 *
 * The second RAM plane (0x26) only exists on TRICOLOR panels, where it holds
 * the RED plane (bit 1 = red); RED is rejected on MONO. On TRICOLOR both
 * planes are shadowed in the driver, so the unselected plane keeps its
 * previous content and the two calls may come in any order. On MONO, RAM
 * 0x26 is the controller-maintained PARTIAL reference (RAM Ping-Pong plus
 * the driver's re-sync); the application never writes it.
 *
 * @param plane plane to write, SSD1681_BITMAP_PLANE_BW by default
 */
esp_err_t esp_lcd_ssd1681_set_bitmap_plane(esp_lcd_panel_handle_t panel,
        esp_lcd_ssd1681_bitmap_plane_t plane);

/**
 * @brief Block until the panel finishes the current refresh
 *
 * Also powers down the analog section left running by a partial refresh (the
 * 0xFC sequence keeps the charge pump on until the next operation). On
 * timeout the driver marks the panel state unknown and the next refresh is
 * forced to FULL. Use a generous timeout for tri-color panels: their full
 * refresh takes ~20 s.
 */
esp_err_t esp_lcd_ssd1681_wait_busy(esp_lcd_panel_handle_t panel, uint32_t timeout_ms);

/**
 * @brief Use a host-side temperature reading for OTP waveform selection
 *
 * By default the controller's internal sensor feeds the "load temperature"
 * step of the update sequences (init sets 0x18 = 0x80). The first call of
 * this function switches the source to the host temperature register
 * (0x18 = 0x48) and writes the value there (0x1A, 12-bit fixed point,
 * celsius * 16 in two's complement; this helper takes plain integer
 * degrees Celsius, clamped to -128..127). From then on the OTP slot
 * selection of every temperature-loading sequence (0xF7/0xFC) follows the
 * injected reading, e.g. from the ESP on-chip sensor.
 *
 * The choice is sticky for the panel handle: the driver replays it, with
 * the most recent value, after every reset()/init() (each returns 0x18 to
 * its POR value). It only matters for OTP-path refreshes; the custom LUT
 * sequences (0xC7/0xCF) never reload the temperature.
 *
 * @note Reading the register back (command 0x1B) requires a MISO line,
 *       which most e-paper modules do not wire.
 *
 * @param celsius temperature in degrees Celsius, clamped to -128..127
 * @return ESP_ERR_INVALID_STATE while refreshing or asleep (register
 *         writes are dropped in both states)
 */
esp_err_t esp_lcd_ssd1681_set_temperature(esp_lcd_panel_handle_t panel, int16_t celsius);

/**
 * @brief Register a refresh-done callback (ISR context)
 *
 * @param cbs Callbacks to register; NULL unregisters all events (and then
 *            user_ctx is ignored). A non-NULL cbs whose on_refresh_done is
 *            NULL clears just that event.
 */
esp_err_t esp_lcd_ssd1681_register_event_callbacks(esp_lcd_panel_handle_t panel,
        esp_lcd_ssd1681_event_callbacks_t *cbs, void *user_ctx);

#ifdef __cplusplus
}
#endif
