/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: CC0-1.0
 */
/*
 * UI of the e-paper employee badge, kept apart from the hardware/refresh
 * plumbing so it can be replaced by any other screen content.
 *
 * SPDX-License-Identifier: CC0-1.0
 */
#pragma once

#include <stdbool.h>
#include <time.h>

#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Create the badge widgets on the active screen
 *
 * @param accent  the single accent color of the layout (red on a tri-color
 *                panel, black elsewhere): the ID band, the mood-icon accents
 *                and the workday progress fill. The name is always black.
 */
void demo_ui_build(lv_color_t accent);

/**
 * @brief Update the time-driven content (mood icon + workday progress)
 *
 * Cheap to call often: nothing changes unless the mood slot or the progress
 * percent moved. Never starts a refresh; the caller decides when to re-render.
 *
 * @param t   the local time of the instant to display
 * @return true if any content changed (the caller should re-render), false if
 *         the bistable glass can simply keep the current image
 */
bool demo_ui_update(const struct tm *t);

#ifdef __cplusplus
}
#endif
