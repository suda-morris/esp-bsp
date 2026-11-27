# E-paper employee badge (SSD1681 + LVGL 9)

A 200x200 employee badge on a black/white (or black/red/white) SSD1681
e-paper panel. The identity block is static - inverted ID band, name,
role, team, seat - and the living half plays on a loop: a 1-bit mood
avatar (drawn per pixel on a canvas) walks an office-day schedule while
a workday progress bar advances one step per simulated hour.

## Hardware

Wiring as in `main/epaper_example_main.c` (ESP32-S3-DevKitC style):

| ESP pin | Function          |
|---------|-------------------|
| 6       | SPI SCLK          |
| 7       | SPI MOSI          |
| 10      | SPI CS            |
| 9       | DC                |
| 4       | RESET             |
| 18      | BUSY              |
| 3V3/GND | power             |

Any 200x200 SSD1681 module works (Waveshare 1.54" V2, Good Display
GDEH0154D67, ...); for an active-low BUSY module set
`.busy_low_active = true` in the panel config.

## Behaviour

- The demo runs a **simulated clock**: one workday hour per 5 real
  minutes, 09:30 -> 19:30, looping. No SNTP or RTC needed. For a real
  badge, replace the simulator with `time()`/SNTP - `demo_ui_update()`
  consumes a plain `struct tm` either way.
- Mood schedule: coffee 08:30+, focus (headphones) 10:00+, lunch 12:00+,
  sleepy 13:30+, smile 15:00+, crescent moon off duty.
- Every content change is a PARTIAL refresh; the driver inserts a FULL
  refresh every 6 partials (DC balance), and the first refresh after
  boot is always FULL (the glass state is unknown to the controller).

## Build & flash

```sh
idf.py set-target esp32s3
idf.py menuconfig   # Example Configuration -> E-paper badge
idf.py flash
```

menuconfig choices:

- **panel type**: black/white (I1, PARTIAL + FULL) or black/red/white
  (RGB565, FULL only; the red accent of the layout turns on);
- **drive partial refresh with the vendor waveform table** (default on,
  mono): the bundled 159-byte differential table - with its drive phase
  stretched for the badge's solid fills, see the comment in
  `main/lut_waveshare_154.h`; off = the panel's OTP Mode-2 waveform;
- **drive full refresh with the vendor waveform table** (default off):
  waveform comparison only, the OTP path is recommended.

## Porting to your own badge

Edit the `BADGE_*` macros at the top of `main/demo_ui.c`. The UI module
(`demo_ui.c/h`) is independent of the hardware plumbing (`lvgl_port.c`,
the main file), so you can replace the screen wholesale and keep the
refresh strategy.
