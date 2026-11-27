# SSD1681 e-Paper driver

A small, explicit driver for SSD1681-based black/white/red e-paper panels
(200x200, SPI), implemented on top of `esp_lcd_panel_io`. It is designed for
*low-refresh displays*, not for emulating a TFT.

Design goals:

- Full and partial refresh are first-class APIs. Both use waveforms
  stored in the panel's own OTP and selected by its temperature sensor; a
  custom MCU waveform is an optional override, not the default.
- The driver is graphics-library agnostic: it accepts the controller's native
  frame format only (bit planes) and never converts from a UI library's pixel
  format. draw_bitmap() is the single upload path; the target RAM plane is
  picked with esp_lcd_ssd1681_set_bitmap_plane(). MONO needs one 1bpp plane
  (LVGL's I1 rows match it as-is); a TRICOLOR frame is two draw_bitmap()
  calls, one for the BW plane and one for the RED plane, and the example
  shows an RGB565 -> planes classifier (LVGL's software renderer only
  supports I1 among the indexed formats, so 2bpp indexed frames cannot be
  rendered).
- Refresh happens on demand: the LVGL refresh timer is paused, a frame is
  rendered with `lv_refr_now()`, `flush_cb` uploads it and starts the waveform
  without waiting, and LVGL's `flush_wait_cb` blocks (yielding the CPU) only
  when the next render actually needs the display again.
- Long-term reliability: the first refresh after init/reset/wake is always
  FULL (the controller cannot know what is on the glass), a FULL refresh is
  forced after a configurable number of partial refreshes, a timeout marks the
  panel state unknown and re-forces FULL, and deep sleep is available for
  storage.

## API in 60 seconds

```c
esp_lcd_ssd1681_config_t cfg = {
    .busy_gpio_num = 18,
    .type = SSD1681_PANEL_MONO,          // or SSD1681_PANEL_TRICOLOR
    .partial_lut = NULL,                    // OTP Mode-2 waveform (recommended)
                                         // or 159 vendor bytes, see below
    .partial_refresh_limit = 3,             // full refresh every 4th update; 0 = default 10
};
esp_lcd_panel_dev_config_t dev = {
    .reset_gpio_num = 4,
    .vendor_config = &cfg,
};
esp_lcd_new_panel_ssd1681(io, &dev, &panel);
esp_lcd_panel_reset(panel);
esp_lcd_panel_init(panel);

// Fill the framebuffer, send it to the controller RAM:
esp_lcd_panel_draw_bitmap(panel, 0, 0, 200, 200, i1_bits);  // native 1bpp BW plane
// A tri-color frame is the same call per plane, with the target selected first:
// esp_lcd_ssd1681_set_bitmap_plane(panel, SSD1681_BITMAP_PLANE_RED);
// esp_lcd_panel_draw_bitmap(panel, 0, 0, 200, 200, red_bits);
// Start the waveform (returns immediately):
esp_lcd_ssd1681_refresh_screen(panel, SSD1681_REFRESH_PARTIAL);
// Block until the glass is stable (also powers down the charge pump
// after an OTP partial refresh):
esp_lcd_ssd1681_wait_busy(panel, 10000);  // tri-color: ~40000 (full takes ~20 s)
// The image stays on the glass with no power; sleep only for long storage:
// esp_lcd_panel_disp_on_off(panel, false);
```

`esp_lcd_ssd1681_refresh_screen()` may also be driven asynchronously: it
returns while the waveform runs, the BUSY interrupt fires the callback
registered with `esp_lcd_ssd1681_register_event_callbacks()`, and the user
calls `esp_lcd_ssd1681_wait_busy()` afterwards.

A complete LVGL 9.6 employee-badge example (no touch, deliberately no
HH:MM clock) lives in `examples/epaper_badge/`. The identity block is
static -- name, role, team, seat, in an inverted ID band -- and the living
half follows the clock: a 1-bit "mood avatar" (drawn per pixel on a canvas)
walks an office-day schedule (coffee, headphones focus, lunch, the
post-lunch dip, a smile; crescent moon off duty and on weekends) while a
workday progress bar advances one step per 10 minutes. A timer checks the
clock every 10 minutes and re-renders only when the content actually moved;
between renders the glass keeps the image with no power at all. Pick the
panel with menuconfig ("E-paper badge"): `Black/white` (I1, PARTIAL + FULL) or
`Black/red/white` (RGB565, FULL only). By default, mono panels drive PARTIAL
refresh with the bundled Waveshare waveform table (`lut_waveshare_154.h`,
0.6 s instead of ~5 s via the panel OTP on some batches). That table is
an example asset: replace it with your own panel's 159-byte LUT, or disable
`Drive partial refresh with the vendor waveform table` to use the OTP path.
Custom tables are not temperature compensated and accumulate ghosting, so
keep a small partial-refresh budget (see the option's help text).
The example uses the asynchronous flush pattern: `flush_cb` starts the
waveform and returns immediately (the CPU stays free), LVGL calls the
registered `flush_wait_cb` before the next render, and the BUSY interrupt
triggers the charge-pump power-down from task context.

### Panel types and native frame formats

The driver accepts the controller's native format only: rows from top to
bottom, 8 pixels per byte with the MSB as the leftmost pixel, 25 bytes per
row for the 200x200 panel.

| `type` | Native frame | RAM planes | Refresh |
|--------|-------------|-----------|---------|
| `SSD1681_PANEL_MONO` | one plane, bit 1 = white, draw_bitmap() (partial areas allowed) | 0x24 = BW, 0x26 = previous BW frame (controller-maintained PARTIAL reference, see RAM Ping-Pong below) | FULL + PARTIAL |
| `SSD1681_PANEL_TRICOLOR` | two planes: BW (bit 1 = white) + RED (bit 1 = red), one draw_bitmap() each after esp_lcd_ssd1681_set_bitmap_plane() | 0x24 = BW, 0x26 = RED | FULL only (PARTIAL downgraded, warned once) |

A tri-color pixel is red when its RED bit is 1, white when its BW bit is 1,
otherwise black (datasheet Table 6-4). Selecting the RED plane is rejected on
MONO panels: RAM 0x26 is the PARTIAL reference there, kept by the controller
through RAM Ping-Pong. On TRICOLOR both planes are shadowed and re-uploaded
on every draw_bitmap(), so the unselected plane keeps its previous content
and the two calls of a tri-color frame may come in any order. Converting from
your UI library's pixel format is the application's job. The example does
it in `flush_cb`: LVGL's I1 rows are the MONO plane layout as-is, and the
tri-color RGB565 frame is classified into the two planes (clearly red ->
red, darker than ~50% gray -> black, otherwise white) right before the two
draw_bitmap() calls. Use pure black/white/red styles and keep anti-aliasing
off for crisp results.

## LUT: what the 159 bytes actually mean

The SSD1681 does not "drive pixels" like an LCD. It applies a *waveform*: a
sequence of voltage pulses on the segment (source) and common (VCOM)
electrodes. The pigment particles in each microcapsule migrate towards one
electrode; after the pulses the pixel is optically stable with **zero power**.
This is why e-paper keeps an image when unplugged, and why a refresh takes
hundreds of milliseconds to seconds.

A waveform must be matched to the panel chemistry, the controller voltage
ranges and the ambient temperature. The SSD1681 stores several waveform
settings (WS) in its OTP, each associated with a temperature range, and
separately for Display Mode 1 (full) and Mode 2 (differential/partial). The
controller samples the on-chip sensor and automatically selects the matching
WS whenever an update sequence includes "load temperature" (0xB1/0xB9/0xF7/
0xFC). **That is the correct source of waveform data; this driver uses it for
both FULL and PARTIAL by default and never invents voltages.**

The 159-byte "LUT" mirrors the WS layout from the SSD1681 datasheet (section
6.7):

| Bytes | Register | Meaning |
|-------|----------|---------|
| 0..59 | 0x32 | `VS[nX-LUTm]`: FOUR 2-bit voltage codes per byte. Each byte is one (LUT, group) pair: phase A in bits 7:6, B 5:4, C 3:2, D 1:0. LUT-major order: bytes 0-11 = LUT0 groups 0-11, 12-23 = LUT1, ... 48-59 = LUT4. Codes: 00=VSS, 01=VSH1, 10=VSL, 11=VSH2. |
| 60..143 | 0x32 | Timing, 7 bytes per group: `TP[nA] TP[nB] SR[nAB] TP[nC] TP[nD] SR[nCD] RP[n]` for the 12 groups. TP is the phase length in frames and **0 skips the phase** (it is not N+1); SR/RP are N+1 repeat counters. |
| 144..149 | 0x32 | `FR[0..11]`: frame rate per group, two 3-bit values per byte (0..7). |
| 150..152 | 0x32 | `XON[0AB..11CD]`: all-gate-on selection, 2 bits per sub-group. |
| 153 | 0x3F | EOPT: `0x22` normal; `0x07` keep source output before power-off. |
| 154 | 0x03 | VGH (0x17 = 20 V). |
| 155..157 | 0x04 | VSH1, VSH2, VSL (source voltages). |
| 158 | 0x2C | VCOM (0x20 = -0.8 V). |

The image RAM bit selects the LUT per pixel (datasheet Table 6-4):
(R,BW) = (0,0) -> LUT0 black, (0,1) -> LUT1 white, (1,0) -> LUT2 red,
(1,1) -> LUT3 = LUT2. In **Display Mode 2** the LUT is instead chosen by the
(previous, new) pixel pair, which is what makes partial refresh possible: the
driver keeps the previous frame in RAM 0x26 and the controller only pulses
pixels that changed.

### When to use a custom waveform

Each refresh mode has its own waveform slot; NULL (the default) selects the
temperature-compensated OTP waveform for that mode:

| Mode | Config field / setter | NULL (default) | Custom 159-byte table |
|------|----------------------|----------------|-----------------------|
| FULL | `full_lut` | `0xF7`, OTP Mode-1 | `0xC7`, no temperature reload |
| PARTIAL | `partial_lut` | `0xFC`, OTP Mode-2 | `0xCF`, no temperature reload |

For FULL, the OTP waveform is almost always the right choice. For PARTIAL,
measure your panel first: some batches store a full-style waveform in their
OTP Mode-2 slot, and only the vendor's differential table (`0xCF`) gives a
fast, flash-free partial refresh on them (see the hardware check below).

Load the right kind of waveform into each slot: display mode 1 selects LUTs
by the new data only, display mode 2 by the (old, new) pair - a full-style
table in `partial_lut` (or a differential table in `full_lut`) produces
wrong content, not just wrong speed. Custom waveforms are never temperature
compensated and are panel- and batch-specific; obtain them from the panel
vendor, GxEPD2 or epdiy, and never tweak single bytes blindly (the VS codes
are only meaningful together with the analog settings at bytes 154-158).
The example ships the current official Waveshare 1.54" V2 tables
(`lut_waveshare_154.h`) byte-for-byte, selectable via menuconfig.

### The 0x22 sequence byte: a one-byte program

Commands like `0xF7`, `0xC7`, `0xCF` are not commands themselves - they are
the single parameter of command 0x22 (Display Update Control 2), and each of
its bits turns one step of the update procedure on or off. The 0x20 Master
Activation then executes whatever program that byte describes:

| bit | step | 0xF7 | 0xC7 | 0xCF | 0xFC |
|-----|------|------|------|------|------|
| 7 | enable clock | x | x | x | x |
| 6 | enable analog (charge pump) | x | x | x | x |
| 5 | load temperature | x | - | - | x |
| 4 | load LUT from OTP | x | - | - | x |
| 3 | ... mode-2 LUT / mode-2 display | - | - | x | x |
| 2 | display | x | x | x | x |
| 1 | disable analog afterwards | x | x | x | - |
| 0 | disable clock afterwards | x | x | x | - |

So `0xF7` reads the temperature, loads the matching OTP mode-1 waveform and
displays it, powering everything down at the end; `0xC7`/`0xCF` skip the
temperature and OTP steps and display with whatever waveform is currently in
the registers (the custom LUT written through 0x32); `0xFC` loads the OTP
mode-2 waveform but leaves the charge pump running (the driver powers it
down with `0x83` once BUSY goes idle). `0xC7` has been in the datasheet's
official sequence list all along - the vendor driver uses it for their
custom full refresh; this driver merely exposes it.

## Full vs partial refresh

- `SSD1681_REFRESH_FULL` drives every pixel through a whole flash/anti-ghost
  waveform: high contrast, no ghosting, slow and visible flashing. Sequence
  `0xF7` (enable clock + analog, load temperature, load OTP Mode-1 LUT,
  display Mode 1, power down), or `0xC7` (display Mode 1, no temperature
  reload) when a custom `full_lut` is loaded.
- `SSD1681_REFRESH_PARTIAL` (MONO only) issues sequence `0xFC` (enable clock +
  analog, load temperature, load OTP Mode-2 LUT, display Mode 2). The
  controller compares the new frame in RAM 0x24 with the previous frame in
  0x26 and only drives changed pixels. What that drive looks like is up to
  the mode-2 waveform, not to mode 2 itself: speed, flashing and ghosting
  are all waveform properties. With a custom waveform the sequence is
  `0xCF` instead (current LUT, no temperature reload, auto power-down).
  The `0xFC` sequence leaves the charge pump on, so
  `esp_lcd_ssd1681_wait_busy()` powers it down (`0x83`) once BUSY goes idle.

The driver automatically downgrades PARTIAL to FULL when:
- the panel is TRICOLOR (0x26 holds the RED plane, there is no reference
  frame),
- the glass content is unknown to the controller (first refresh after
  init/reset/wake, or after a timed-out waveform -- the image is bistable
  and survives resets, the controller RAM does not),
- or the partial-refresh budget is exhausted (`partial_refresh_limit`: 0 selects
  a default of 10, 0xFF disables the counter) to re-balance the film.

The right budget depends on what the partial waveform actually drives, and
that varies between panel batches. Some batches store a full-style waveform
in the OTP Mode-2 slot: for them `0xFC` brings no speed and no flash
benefit, the only real fast refresh is the vendor partial LUT (`0xCF`, ~0.6 s
on the same glass) - whose minimal pulses do accumulate ghosting, so keep a
small budget (3-10) with custom tables. Other batches are truly differential
at ~0.4 s on `0xFC`. Judge by your own panel (the hardware check below shows
how).

### Temperature and waveform selection

The OTP stores several waveform variants, one per temperature range, and
the "load temperature" step of the update sequences (0xB1/0xF7/0xFC) makes
the controller pick the slot matching its temperature register. Two ways
to feed that register:

- Do nothing (default): the controller's own sensor (init selects it with
  0x18 = 0x80) feeds the register automatically.
- Use a host-side reading: call `esp_lcd_ssd1681_set_temperature()` before
  the refresh. The first call switches the source (0x18 = 0x48, built-in
  sensor off) and writes the value to 0x1A; the choice is sticky and the
  driver replays it after every reset/re-init. Temperature is app policy -
  the driver deliberately provides only this primitive, not a callback, so
  how and when to read a sensor stays in the application. The example reads
  the ESP's on-chip sensor (+/-2 C-ish, well within an OTP slot width).

Reading the register back (0x1B) needs a MISO line, which e-paper modules
typically do not wire.

Custom 159-byte waveforms (partial_lut) bypass all of this: they are written
to the waveform registers directly and the 0xCF display sequence never
reloads the temperature, so they are not temperature compensated (the
driver skips the temperature read on that path). This is
another reason to keep FULL refreshes on the OTP path: the budget-forced
FULL re-stabilizes the film with a temperature-compensated waveform.

### Refresh strategy vs LVGL render mode

Two independent "full/partial" choices:

- The refresh strategy (esp_lcd_ssd1681_refresh_screen FULL vs PARTIAL) is
  about waveforms and chemistry: mono panels should run PARTIAL (mode-2
  differential) with the budget-forced FULL re-balance, tri-color panels
  can only run FULL. This dominates the user experience; it is what the
  example configures.
- The LVGL render mode is only about RAM: FULL render mode uses one
  screen-sized buffer (5 KB mono, 80 KB tri-color) and lets the MONO
  buffer be passed through as the native plane with zero conversion.
  PARTIAL render mode needs a small tile buffer (~6 KB) and a flush_cb
  that handles per-tile geometry, but works with this driver as-is at the
  cost of one full-plane upload per tile (~50 ms per screen over SPI) -
  invisible next to the 0.4 s to 20 s waveform. Rule of thumb: keep FULL
  render mode on chips with headroom, switch to PARTIAL for tri-color
  panels on small-RAM targets (e.g. ESP32-C3, saving ~73 KB).

### RAM Ping-Pong (MONO)

On mono panels the controller itself maintains the PARTIAL reference plane
through its "RAM Ping-Pong" function (register 0x37, bit F[6]): after every
partial refresh the displayed frame becomes the reference of the next one, so
the application writes only RAM 0x24. This saves one 5 KB plane upload per
draw_bitmap() and needs no reference shadow buffer in the driver. Two
datasheet details shape the implementation:

- The register is cleared by every (soft or hard) reset, so reset() and
  init() both re-arm it (the vendor partial-refresh path programs it the
  same way: bytes `00 00 00 00 00 40 00 00 00 00`).
- "The RAM Ping-Pong function is not supported for Display Mode 1": a
  FULL refresh does not update the reference. The driver therefore
  re-synchronizes RAM 0x26 once, at the first draw_bitmap() after
  init/reset and after every FULL refresh or timeout: before merging the
  new frame, bw_ram still holds the previous frame, which is what the
  glass shows.

Not applicable to TRICOLOR panels: they never run Display Mode 2 (RAM 0x26
is the RED plane there). If partial-refresh content misbehaves on your panel
batch (e.g. stuck pixels after a FULL refresh followed by partial refreshes),
the batch's reference maintenance differs from the assumed one: re-seed
RAM 0x26 by hand - select `SSD1681_BITMAP_PLANE_REF` and draw the frame
currently on the glass (see `esp_lcd_ssd1681_set_bitmap_plane()`).

### Hardware check: the OTP "partial" waveform is a full-style one

Measured on the Waveshare 1.54" V2 (GDEH0154D67 / FPC-8101) batch used for
development, refreshing an **identical** frame so only the waveform itself is
measured:

| Path | Sequence | BUSY time |
|------|----------|-----------|
| OTP full | `0xF7` | 5188 ms |
| OTP partial | `0xFC` | 5021 ms |
| Waveshare partial LUT | `0xCF` | 621 ms |

The OTP partial path is indistinguishable from a full refresh: it drives the
whole panel and flashes even when nothing changed. That batch's OTP has no
usable differential waveform, and the vendor table through `0xCF` is the
only fast path there. Keep the partial-refresh budget small with that table:
it is not temperature compensated and accumulates ghosting (see above).
Border driving is a second reason: the partial path lets VBD follow VCOM
(`0x3C = 0x80`) to suppress border blink, which suits a minimal differential
waveform; under a full-style `0xFC` the border is driven differently than
under `0xF7` and can look off - use the vendor table on such panels.

## Migration from the previous driver revision

| Previous API | Now |
|--------------|-----|
| `epaper_panel_set_custom_lut()` | Config fields `full_lut` / `partial_lut` (159 bytes each, applied per refresh mode); NULL selects the panel's OTP waveform |
| `esp_lcd_panel_ssd1681_load_otp_lut()` | Removed: the temperature-loading step of sequences `0xF7`/`0xFC` selects the OTP waveform itself |
| `epaper_panel_set_bitmap_color()` | `esp_lcd_ssd1681_set_bitmap_plane()` + `draw_bitmap()` per plane (tri-color frames push both planes, so red never lingers) |
| `epaper_panel_refresh_screen()` | `esp_lcd_ssd1681_refresh_screen(panel, mode)` with explicit `SSD1681_REFRESH_FULL/PARTIAL`; the mode is reported back through the refresh-done callback |
| `epaper_panel_register_event_callbacks()` | `esp_lcd_ssd1681_register_event_callbacks()` (unchanged role) |

The frame format is now the controller's native bit plane(s) only (LVGL 9
`I1` for mono); the palette-conversion helpers of the old driver are gone.
`non_copy_mode` and the hard-coded init-time LUT load have no replacement:
RAM Ping-Pong plus the `needs_full` invariant cover what they papered over.

## Hard-won rules for e-paper

1. **Refresh rate is a chemistry problem.** Do not update more often than
   necessary. The badge example re-renders only when its content moves
   (a 10-minute check) and the panel sleeps at ~1 uA in between.
2. **Always finish the waveform.** BUSY high means the high-voltage charge
   pump is active. Do not write RAM, enter deep sleep, or toggle reset while
   BUSY is high. The driver gates all operations on its busy state, is
   serialized by an internal lock, and marks the panel "unknown" (forcing the
   next FULL refresh) whenever a wait times out.
3. **The glass survives everything the controller does not.** A reset, a
   crash or a power cycle leaves the old image on the bistable glass while
   the RAM starts blank. After any of these the first refresh must be FULL;
   the driver enforces this, do not try to bypass it.
4. **Partial refreshes need a budget.** A few dozen partial updates without a
   full refresh will permanently grey the display. `partial_refresh_limit` is
   not optional for a product.
5. **Temperature matters.** OTP waveforms are selected per temperature range
   by the controller. Custom MCU LUTs are not compensated at all: the 0xCF
   sequence never reloads the temperature.
6. **Power sequencing.** The image is bistable and uses no power once the
   waveform ends. PARTIAL (0xFC) leaves the charge pump on until
   `esp_lcd_ssd1681_wait_busy()` or the next sequence powers it down. Use
   `esp_lcd_panel_disp_on_off(panel, false)` (deep sleep 1, RAM kept, BUSY
   goes high) before long storage; waking requires a hardware reset plus
   `init()` and a re-sent frame.

## Command coverage

`esp_lcd_panel_mirror(mirror_y)` is supported in hardware: it sets the TB
bit of 0x01 and reverses the gate scan, a pixel-exact vertical flip
(verified on hardware). `mirror_x` and `swap_xy` return
ESP_ERR_NOT_SUPPORTED with the physical reason: the 8 pixels of a RAM byte
are a fixed horizontal group, so the controller cannot transpose them or
reverse them within a byte - an X mirror needs software bit reversal and a
90 degree rotation needs a software transpose, both better done in the
rendering library.

The driver uses every command needed by the refresh pipeline: 0x12 SWRST,
0x01 driver output, 0x11 data entry, 0x44/0x45/0x4E/0x4F RAM window and
cursor, 0x24/0x26 plane writes, 0x32/0x3F/0x03/0x04/0x2C waveform (directly
or as the analog tail of a 159-byte table), 0x18/0x1A temperature,
0x20/0x22 update execution, 0x21 inversion, 0x37 ping-pong, 0x3C border,
0x10 deep sleep. Commands deliberately not used:

| Command | What it does | Why not |
|---------|--------------|---------|
| 0x1B, 0x27/0x41, 0x2F, 0x2D, 0x14/0x15 | Read back temperature, RAM, status, OTP display option; HV/VCI detection | Need a MISO line - e-paper modules do not wire one |
| 0x2A, 0x39, 0x28/0x29 | Program VCOM into OTP, OTP program mode, VCOM sensing | Factory calibration, used once per panel on the production line |
| 0x18 = 0x48, 0x1C | External I2C temperature sensor | Requires an I2C sensor on the panel; the internal sensor and the host injection (0x1A) cover everything else |
| 0x46/0x47 | Auto-fill RAM with regular patterns | Production test; an application fills planes itself |
| 0x0C | Booster soft start (phase currents/duration, POR 8B/9C/96/0F) | The POR values have been proven by the reference drivers on this panel; only a very weak supply (coin-cell direct drive) might need to shape the pump startup surge - if so, send it before init from the application side |
| 0x2B | VCOM glitch reduction | Not used by any reference driver for this panel |
| 0x10 = 0x03 | Deep Sleep Mode 2 (RAM not retained) | Saves 0.3 uA over Mode 1; not worth an API (Mode 1 is ~1 uA already) |
| 0x01 GD/SM bits | Gate pair/interlace scan patterns | Panel-wiring variants only; the default POR pattern is correct for these modules (TB, the vertical mirror bit, IS used - see below) |

## Relationship to epdiy / FastEPD / GxEPD2

- [epdiy](https://github.com/vroland/epdiy) uses per-panel *waveform files*
  with multiple temperature ranges and draw modes (GC16, GL16, DU), then
  builds the output LUT in software for a parallel e-paper controller. The
  vendor source for those is the E Ink `*.wbf` format (16x16 grayscale
  transition matrices per temperature range and mode), which epdiy converts
  to JSON and then to C headers at build time
  (`scripts/waveform_hdrgen.py --temperature-range/--export-modes`), leaving
  only table look-up at runtime. That pipeline is deliberately NOT mirrored
  here: no public `.wbf` exists for SSD1681-class SPI panels (their
  multi-temperature, multi-mode waveform is the controller OTP this driver
  already uses), and the `.wbf` grayscale-phase model does not map onto the
  SSD1681's 159-byte hardware LUT register image. If a multi-temperature
  vendor table for this glass ever becomes available, the seam is
  `partial_lut`: extend it to an array of { temperature range, 159-byte LUT }
  and add a build-time converter script in the epdiy spirit.
- [FastEPD](https://github.com/bitbank2/FastEPD) shows how much performance
  lies in the output stage (I2S + cached line buffers). Our SPI panel IO uses
  DMA; the significant optimization here is avoiding per-pixel conversion in
  the flush path.
- [GxEPD2](https://github.com/ZinggJM/GxEPD2) is the reference for the
  1.54" SSD1681 panel. Its `GxEPD2_154_D67` class uses `0xF7` for full and
  `0xFC` (OTP waveform) for partial, but that works only on batches whose
  OTP actually contains a Mode-2 waveform. For panels without one (such as
  FPC-8101 / Waveshare V2) its `GxEPD2_150_BN` class writes a 153-byte
  differential waveform to the registers instead, leaving the panel's
  factory-calibrated analog voltages untouched -- an alternative to the
  bundled Waveshare table. GxEPD2 also forces the first
  refresh after reset to be full, the pattern our `needs_full` invariant
  follows.

To adapt another panel: the geometry (200x200) is baked into the RAM
windows, plane sizes and gate scan on purpose - a panel of another
resolution needs its own driver, not this one with tweaked fields. Within
the 200x200 SSD1681 family, adaptation means supplying the vendor 159-byte
tables (`full_lut`/`partial_lut`), the panel `type` and `busy_low_active`;
if a panel uses different OTP display modes, change the sequences in
`esp_lcd_ssd1681_refresh_screen()`.

## License

Apache-2.0; example code CC0-1.0.
