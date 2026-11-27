/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: CC0-1.0
 */
/*
 * UI of the e-paper employee badge: a layout tuned for 200x200 px, black on
 * white with a single accent color (red on tri-color panels). The static
 * half is the identity block (name, role, team, seat); the living half is
 * the "mood avatar" - the photo frame of a paper badge, replaced by a 1-bit
 * icon that follows the office-day rhythm - and a workday progress bar that
 * moves in 10-minute steps. Everything drawn on the canvas is pure
 * black/white/accent, which is exactly what the tri-color classifier reads
 * best.
 *
 * SPDX-License-Identifier: CC0-1.0
 */
#include <math.h>

#include "demo_ui.h"

#define EPD_WIDTH  200

/* ---- badge identity: the one block an application is expected to edit ---- */
#define BADGE_BAND    "ESP.WORKS"   /* 16px: with AA off a 12px white-on-black stroke is 1 px and unreadable on e-ink */
#define BADGE_NAME    "MORRIS"   /* 28px hero size: keep it short, or drop to 24px */
#define BADGE_ROLE    "Firmware Engineer"
#define BADGE_TEAM    "BSP"
#define BADGE_SEAT    "A-42 / 0267"

/* ---- the workday the progress bar measures ---- */
#define WORK_START_MIN (9 * 60)
#define WORK_END_MIN   (18 * 60)

typedef enum {
    MOOD_MOON = 0,   /* off duty / weekend: crescent + star        */
    MOOD_COFFEE,     /* 08:30 arrival: cup, saucer, rising steam   */
    MOOD_FOCUS,      /* 10:00 deep work: face wearing headphones   */
    MOOD_LUNCH,      /* 12:00: bowl and chopsticks                 */
    MOOD_SLEEPY,     /* 13:30 post-lunch dip: closed eyes + Z      */
    MOOD_SMILE,      /* 15:00 second wind: wide smile, warm dots   */
    MOOD_COUNT
} mood_t;

/* mood slot start times (minutes), last match wins; outside = MOON */
static const struct {
    int start_min;
    mood_t mood;
} s_schedule[] = {
    { 8 * 60 + 30, MOOD_COFFEE },
    { 10 * 60,     MOOD_FOCUS  },
    { 12 * 60,     MOOD_LUNCH  },
    { 13 * 60 + 30, MOOD_SLEEPY },
    { 15 * 60,     MOOD_SMILE  },
    { 18 * 60 + 30, MOOD_MOON  },
};


#define AV_SIZE 72
static uint8_t s_avatar_buf[AV_SIZE * AV_SIZE * 2];  /* RGB565 canvas */

static lv_color_t s_accent;

static lv_obj_t *g_avatar;
static lv_obj_t *g_bar;
static lv_obj_t *g_pct_lbl;

static mood_t s_last_mood = MOOD_COUNT;   /* invalid: forces the first draw */
static int s_last_pct = -1;

/* ------------------------------------------------------------------ */
/* widget helpers: flat 1-bit blocks, no themes, no surprises           */
/* ------------------------------------------------------------------ */

static lv_obj_t *make_label(lv_obj_t *parent, const lv_font_t *font, lv_color_t color, int letter_space)
{
    lv_obj_t *lbl = lv_label_create(parent);
    lv_label_set_text(lbl, "");
    lv_obj_set_style_text_font(lbl, font, 0);
    lv_obj_set_style_text_color(lbl, color, 0);
    if (letter_space) {
        lv_obj_set_style_text_letter_space(lbl, letter_space, 0);
    }
    return lbl;
}

static lv_obj_t *make_block(int x, int y, int w, int h, lv_color_t color)
{
    lv_obj_t *o = lv_obj_create(lv_screen_active());
    lv_obj_set_pos(o, x, y);
    lv_obj_set_size(o, w, h);
    lv_obj_set_style_bg_color(o, color, 0);
    lv_obj_set_style_border_width(o, 0, 0);
    lv_obj_set_style_radius(o, 0, 0);
    lv_obj_set_style_pad_all(o, 0, 0);
    lv_obj_set_scrollable(o, false);  /* LVGL 9.6: dedicated setter */
    return o;
}

/* ------------------------------------------------------------------ */
/* 1-bit canvas primitives: five colors do not exist here, only three  */
/* ------------------------------------------------------------------ */

static void av_px(int x, int y, lv_color_t c)
{
    if (x >= 0 && x < AV_SIZE && y >= 0 && y < AV_SIZE) {
        lv_canvas_set_px(g_avatar, x, y, c, LV_OPA_COVER);
    }
}

static void av_hline(int x0, int x1, int y, lv_color_t c)
{
    for (int x = x0; x <= x1; x++) {
        av_px(x, y, c);
    }
}

static void av_vline(int y0, int y1, int x, lv_color_t c)
{
    for (int y = y0; y <= y1; y++) {
        av_px(x, y, c);
    }
}

static void av_rect(int x, int y, int w, int h, lv_color_t c)
{
    av_hline(x, x + w - 1, y, c);
    av_hline(x, x + w - 1, y + h - 1, c);
    av_vline(y, y + h - 1, x, c);
    av_vline(y, y + h - 1, x + w - 1, c);
}

static void av_line(int x0, int y0, int x1, int y1, lv_color_t c)
{
    /* Bresenham: any direction, always connected - text-free icons need strokes */
    const int dx = abs(x1 - x0), dy = -abs(y1 - y0);
    const int sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;
    for (;;) {
        av_px(x0, y0, c);
        if (x0 == x1 && y0 == y1) {
            break;
        }
        const int e2 = 2 * err;
        if (e2 >= dy) {
            err += dy;
            x0 += sx;
        }
        if (e2 <= dx) {
            err += dx;
            y0 += sy;
        }
    }
}

static void av_disc(int cx, int cy, int r, lv_color_t c)
{
    for (int y = -r; y <= r; y++) {
        const int x = (int)(sqrtf((float)(r * r - y * y)) + 0.5f);
        av_hline(cx - x, cx + x, cy + y, c);
    }
}

/* parametric arc, thick by default so 1-bit never breaks into dots */
static void av_arc(int cx, int cy, int r, double a0, double a1, lv_color_t c)
{
    const double steps = (a1 - a0) * (r + 1.0);
    for (int i = 0; i <= (int)steps; i++) {
        const double a = a0 + (a1 - a0) * i / steps;
        const int x = cx + (int)lround(r * cos(a));
        const int y = cy + (int)lround(r * sin(a));
        av_px(x, y, c);
        av_px(x, y + 1, c);
    }
}

/* ------------------------------------------------------------------ */
/* the mood icons                                                      */
/* ------------------------------------------------------------------ */

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define TAU     (2.0 * M_PI)
#define HALFPI  (M_PI / 2.0)

/* face shared by four moods: ring at (36,42), r=17 */
static void av_face_base(const lv_color_t k)
{
    av_arc(36, 42, 17, 0, TAU, k);
}

static void draw_mood(mood_t mood)
{
    const lv_color_t k = lv_color_black();
    lv_canvas_fill_bg(g_avatar, lv_color_white(), LV_OPA_COVER);

    switch (mood) {
    case MOOD_MOON: {
        /* waning crescent + one accent star: off duty, also the weekend face */
        av_disc(30, 42, 15, k);
        av_disc(38, 36, 13, lv_color_white());
        av_hline(49, 59, 16, s_accent);
        av_vline(11, 21, 54, s_accent);
        av_line(50, 12, 58, 20, s_accent);
        av_line(58, 12, 50, 20, s_accent);
        break;
    }
    case MOOD_COFFEE: {
        /* cup + handle + saucer, steam zig-zags upward in accent color */
        av_rect(21, 30, 26, 22, k);
        av_arc(51, 41, 7, -HALFPI, HALFPI, k);
        av_hline(14, 58, 56, k);
        for (int i = 0; i < 3; i++) {
            const int bx = 26 + i * 8;
            for (int y = 0; y < 12; y++) {
                av_px(bx + ((y / 3) % 2), 12 + i * 2 + y, s_accent);
            }
        }
        break;
    }
    case MOOD_FOCUS: {
        /* face + over-ear headphones; the pads are the only red */
        av_face_base(k);
        av_rect(30, 37, 3, 4, k);      /* eyes, unread mail is not allowed */
        av_rect(40, 37, 3, 4, k);
        av_hline(32, 40, 50, k);       /* mouth: a line. fully committed */
        av_arc(36, 42, 21, M_PI, TAU, k);  /* band over the head */
        av_arc(36, 42, 20, M_PI, TAU, k);
        av_disc(15, 42, 4, s_accent);  /* pads */
        av_disc(57, 42, 4, s_accent);
        break;
    }
    case MOOD_LUNCH: {
        /* bowl rim + belly, chopsticks leaning in from the corner */
        av_arc(36, 34, 16, 0, M_PI, k);
        av_hline(20, 52, 34, k);
        av_line(41, 8, 27, 31, s_accent);
        av_line(48, 10, 34, 31, s_accent);
        break;
    }
    case MOOD_SLEEPY: {
        /* closed eyes (u arcs), small open mouth, one big accent Z */
        av_face_base(k);
        av_arc(29, 38, 4, 0, M_PI, k);
        av_arc(43, 38, 4, 0, M_PI, k);
        av_disc(36, 49, 3, k);
        av_hline(50, 62, 8, s_accent);
        av_line(62, 8, 50, 22, s_accent);
        av_hline(50, 62, 22, s_accent);
        break;
    }
    case MOOD_SMILE: {
        /* second wind: wide smile, two warm dots for cheeks */
        av_face_base(k);
        av_rect(30, 37, 3, 4, k);
        av_rect(40, 37, 3, 4, k);
        av_arc(36, 40, 11, 0.15 * M_PI, 0.85 * M_PI, k);
        av_disc(24, 47, 3, s_accent);
        av_disc(48, 47, 3, s_accent);
        break;
    }
    default:
        break;
    }
    lv_obj_invalidate(g_avatar);
}

/* ------------------------------------------------------------------ */
/* schedule                                                            */
/* ------------------------------------------------------------------ */

static mood_t mood_for(const struct tm *t)
{
    if (t->tm_wday == 0 || t->tm_wday == 6) {
        return MOOD_MOON;   /* the badge knows priorities */
    }
    const int min = t->tm_hour * 60 + t->tm_min;
    mood_t mood = MOOD_MOON;
    for (size_t i = 0; i < sizeof(s_schedule) / sizeof(s_schedule[0]); i++) {
        if (min >= s_schedule[i].start_min) {
            mood = s_schedule[i].mood;
        }
    }
    return mood;
}

/* -1 = weekend/off: the bar shows OFF instead of a percentage */
static int workday_pct(const struct tm *t)
{
    if (t->tm_wday == 0 || t->tm_wday == 6) {
        return -1;
    }
    const int min = t->tm_hour * 60 + t->tm_min;
    const int span = WORK_END_MIN - WORK_START_MIN;
    int pct = (min - WORK_START_MIN) * 100 / span;
    if (pct < 0) {
        pct = 0;
    }
    if (pct > 100) {
        pct = 100;
    }
    return pct;
}

/* ------------------------------------------------------------------ */
/* screen                                                              */
/* ------------------------------------------------------------------ */

void demo_ui_build(lv_color_t accent)
{
    s_accent = accent;
    lv_obj_t *scr = lv_screen_active();
    lv_obj_set_style_bg_color(scr, lv_color_white(), 0);
    lv_obj_set_style_pad_all(scr, 0, 0);

    /* the ID band: inverted block, the boldest thing 1-bit can say */
    lv_obj_t *band = make_block(6, 6, EPD_WIDTH - 12, 28, s_accent);
    /* the label must be a CHILD of the band, or "centered" would center it
     * on the white screen and white-on-white makes the text disappear.
     * 24px for white-on-black: negative text needs ~3 px strokes to stay
     * readable on e-ink (white is a gap in the black pigment field, its
     * edges bleed), and AA is off to keep those edges hard. */
    lv_obj_t *band_lbl = make_label(band, &lv_font_montserrat_24, lv_color_white(), 2);
    lv_label_set_text(band_lbl, BADGE_BAND);
    lv_obj_center(band_lbl);

    /* identity: name in black, always (a red name is a warning sign, not a person) */
    lv_obj_t *name = make_label(scr, &lv_font_montserrat_28, lv_color_black(), 2);
    lv_label_set_text(name, BADGE_NAME);
    lv_obj_set_pos(name, 10, 38);

    lv_obj_t *role = make_label(scr, &lv_font_montserrat_16, lv_color_black(), 0);
    lv_label_set_text(role, BADGE_ROLE);
    lv_obj_set_pos(role, 10, 74);

    /* divider, reinforced by an accent tab */
    make_block(10, 94, EPD_WIDTH - 20, 1, lv_color_black());
    make_block(10, 93, 36, 3, s_accent);

    /* info grid (left), avatar well (right) */
    lv_obj_t *cap = make_label(scr, &lv_font_montserrat_14, lv_color_black(), 1);
    lv_label_set_text(cap, "TEAM");
    lv_obj_set_pos(cap, 10, 102);
    lv_obj_t *val = make_label(scr, &lv_font_montserrat_16, lv_color_black(), 0);
    lv_label_set_text(val, BADGE_TEAM);
    lv_obj_set_pos(val, 10, 116);

    cap = make_label(scr, &lv_font_montserrat_14, lv_color_black(), 1);
    lv_label_set_text(cap, "SEAT / ID");
    lv_obj_set_pos(cap, 10, 138);
    val = make_label(scr, &lv_font_montserrat_16, lv_color_black(), 0);
    lv_label_set_text(val, BADGE_SEAT);
    lv_obj_set_pos(val, 10, 152);

    g_avatar = lv_canvas_create(scr);
    lv_canvas_set_buffer(g_avatar, s_avatar_buf, AV_SIZE, AV_SIZE, LV_COLOR_FORMAT_RGB565);
    lv_obj_set_pos(g_avatar, 118, 100);
    lv_obj_set_style_border_width(g_avatar, 1, 0);
    lv_obj_set_style_border_color(g_avatar, lv_color_black(), 0);
    lv_obj_set_style_pad_all(g_avatar, 2, 0);
    lv_obj_set_style_radius(g_avatar, 2, 0);

    /* workday progress */
    make_block(10, 176, EPD_WIDTH - 20, 1, lv_color_black());
    cap = make_label(scr, &lv_font_montserrat_14, lv_color_black(), 1);
    lv_label_set_text(cap, "WORKDAY");
    lv_obj_set_pos(cap, 10, 179);

    g_pct_lbl = make_label(scr, &lv_font_montserrat_14, lv_color_black(), 0);
    lv_obj_set_width(g_pct_lbl, EPD_WIDTH - 110);
    lv_obj_set_style_text_align(g_pct_lbl, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_set_pos(g_pct_lbl, 100, 177);

    g_bar = lv_bar_create(scr);
    lv_obj_set_pos(g_bar, 10, 194);
    lv_obj_set_size(g_bar, EPD_WIDTH - 20, 5);
    lv_bar_set_range(g_bar, 0, 100);
    lv_obj_set_style_bg_color(g_bar, lv_color_white(), LV_PART_MAIN);
    lv_obj_set_style_border_width(g_bar, 1, LV_PART_MAIN);
    lv_obj_set_style_border_color(g_bar, lv_color_black(), LV_PART_MAIN);
    lv_obj_set_style_bg_color(g_bar, s_accent, LV_PART_INDICATOR);
    lv_obj_set_style_radius(g_bar, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(g_bar, 0, LV_PART_INDICATOR);
}

bool demo_ui_update(const struct tm *t)
{
    const mood_t mood = mood_for(t);
    const int pct = workday_pct(t);

    if (mood == s_last_mood && pct == s_last_pct) {
        return false;   /* the glass keeps the image; no waveform, no wear */
    }

    if (mood != s_last_mood) {
        draw_mood(mood);
        s_last_mood = mood;
    }
    if (pct == -1) {
        lv_label_set_text(g_pct_lbl, "OFF");
        lv_bar_set_value(g_bar, 0, LV_ANIM_OFF);
    } else {
        lv_label_set_text_fmt(g_pct_lbl, "%d%%", pct);
        lv_bar_set_value(g_bar, pct, LV_ANIM_OFF);
    }
    s_last_pct = pct;
    return true;
}
