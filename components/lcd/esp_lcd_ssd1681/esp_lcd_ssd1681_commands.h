/*
 * SPDX-FileCopyrightText: 2023-2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <stdint.h>

/* SSD1681 command set (datasheet rev 0.13).
 *
 * X addresses are expressed in bytes of 8 pixels, Y addresses in rows. The
 * SSD1681 has two 200x200 bit planes: BW RAM (0x24) and RED RAM (0x26).
 * Their bit values map to LUTs as follows (datasheet Table 6-4):
 *   (R,BW) = (0,0) -> LUT0 (black), (0,1) -> LUT1 (white)
 *   (1,0) -> LUT2 (red),            (1,1) -> LUT3 (= LUT2)
 * In Display Mode 2 the LUT is instead selected by the (previous, new) pixel
 * pair, so only pixels whose value changed are driven.
 */

#define SSD1681_CMD_SWRST                   0x12  /* Software reset */
#define SSD1681_CMD_SLEEP                   0x10  /* Deep sleep */
#define SSD1681_PARAM_SLEEP_MODE_1          0x01  /* Keep RAM; wake via hardware reset */

#define SSD1681_CMD_OUTPUT_CTRL             0x01  /* Driver output control: MUX, scan direction */
#define SSD1681_OUTPUT_CTRL_TB_SCAN_REVERSE       0x01  /* B[0]: scan G199->G0, a pixel-exact vertical flip */
#define SSD1681_CMD_DATA_ENTRY_MODE         0x11  /* Address counter increment mode */
#define SSD1681_PARAM_DATA_ENTRY_MODE_Y_X   0x03  /* Y increment, X increment */
#define SSD1681_CMD_SET_RAMX_START_END      0x44  /* RAM X start/end, byte units */
#define SSD1681_CMD_SET_RAMY_START_END      0x45  /* RAM Y start/end, row units */
#define SSD1681_CMD_SET_INIT_X_ADDR         0x4E  /* RAM X address counter */
#define SSD1681_CMD_SET_INIT_Y_ADDR         0x4F  /* RAM Y address counter */

#define SSD1681_CMD_WRITE_BW_RAM            0x24
#define SSD1681_CMD_WRITE_RED_RAM           0x26
/* 0x27/0x41 (RAM and RAM-option read-back) are deliberately not defined:
 * every read needs a MISO line that e-paper modules do not wire. The
 * README's "Command coverage" table is the authoritative list. */

#define SSD1681_CMD_SET_BORDER_WAVEFORM     0x3C  /* VBD border driving */
/* A[7:6]=00 (GS transition), A[2]=1 (follow LUT), A[1:0]=01 (LUT1).
 * This is the vendor full-refresh value. A[2]=0 would additionally output
 * VCOM on the RED/VBD pin during transitions, which a mono module does not
 * need and can make the border flicker. */
#define SSD1681_PARAM_BORDER_FOLLOW_LUT     0x05
#define SSD1681_PARAM_BORDER_FOLLOW_VCOM    0x80  /* A[7:6]=10: follow VCOM, no pulse (partial refresh) */
#define SSD1681_CMD_SET_TEMP_SENSOR         0x18  /* Source for the "load temperature" step
                                                   * of the update sequences (0xF7/0xFC):
                                                   * that step picks the OTP waveform slot
                                                   * matching the temperature register (0x1A). */
#define SSD1681_PARAM_TEMP_INTERNAL         0x80  /* Built-in sensor continuously overrides 0x1A. */
#define SSD1681_PARAM_TEMP_HOST             0x48  /* Built-in sensor off; 0x1A holds a host value. */
#define SSD1681_CMD_WRITE_TEMPERATURE       0x1A  /* 12-bit value = celsius*16 (2's complement),
                                                   * 2 bytes: A11..A4 then A3..A0 << 4 (datasheet 6.8.3).
                                                   * Used by the "load temperature" step of the update
                                                   * sequences to select the OTP waveform slot. */

/* Command 0x37: Write Register for Display Option, 10 data bytes A..J.
 * A[7] spare VCOM OTP selection; B..E and F[3:0] declare the display mode
 * of the OTP waveform slots; F[6] is the RAM Ping-Pong enable for
 * DISPLAY Mode 2 (after every mode-2 refresh the controller itself keeps
 * the displayed frame as the next reference, so the MCU only writes RAM
 * 0x24); G..J are module ID / waveform version. Datasheet remark: the
 * function is not supported for Display Mode 1. */
#define SSD1681_CMD_WRITE_DISPLAY_OPTION    0x37
#define SSD1681_PARAM_PINGPONG_ENABLE       0x40  /* F[6]; data: 0,0,0,0,0,0x40,0,0,0,0 */

/* Command 0x21: RAM content option for the display update.
 * A[7:4] = RED RAM, A[3:0] = BW RAM; per nibble:
 *   0000 normal, 0100 bypass content as 0, 1000 inverse. */
#define SSD1681_CMD_DISP_UPDATE_CTRL1       0x21
#define SSD1681_RAM_CONTENT_NORMAL           0x0  /* RAM data is used as written */
#define SSD1681_RAM_CONTENT_BYPASS           0x4  /* RAM data is read as 0 for this update */
#define SSD1681_RAM_CONTENT_INVERSE          0x8  /* RAM data is read inverted */

/* Command 0x21 (Display Update Control 1): low nibble = BW RAM option,
 * high nibble = RED RAM option (0000 normal, 0100 bypass, 1000 inverse).
 * The driver always applies the same option to both planes. */
#define SSD1681_UPDATE_CTRL1_NORMAL          0x00
#define SSD1681_UPDATE_CTRL1_INVERSE         0x88

/* Command 0x22 (Display Update Control 2): a one-byte program whose bits
 * turn the steps of the update procedure on/off; Master Activation (0x20)
 * executes it. Bit 7 enable clock, 6 enable analog, 5 load temperature,
 * 4 load LUT from OTP, 3 mode 2, 2 display, 1 disable analog, 0 disable
 * clock. The README has the per-sequence table. These are the datasheet's
 * official sequence bytes. */
#define SSD1681_CMD_DISP_UPDATE_CTRL2       0x22
#define SSD1681_SEQ_FULL_OTP                0xF7  /* OTP Mode-1, temperature compensated */
#define SSD1681_SEQ_FULL_CUSTOM             0xC7  /* current Mode-1 LUT, no temperature reload */
#define SSD1681_SEQ_PARTIAL_OTP             0xFC  /* OTP Mode-2, leaves the charge pump on */
#define SSD1681_SEQ_PARTIAL_CUSTOM          0xCF  /* current Mode-2 LUT, auto power-down */
#define SSD1681_SEQ_POWER_OFF               0x83  /* charge pump down between updates */

#define SSD1681_CMD_MASTER_ACTIVATE         0x20

/* Waveform Setting (159 bytes), see esp_lcd_panel_ssd1681.h for the layout.
 * 0..59:   VS[nX-LUTm], four 2-bit voltage codes per byte, LUT-major order
 * 60..143: TP[nA..nD], SR[nAB/nCD], RP[n] for groups 0..11
 * 144..149: FR[0..11], frame rate (two 3-bit values per byte)
 * 150..152: XON[0AB..11CD], all-gate-on selection
 * 153: EOPT (0x22 normal, 0x07 keep source output before power off)
 * 154: VGH, 155: VSH1, 156: VSH2, 157: VSL, 158: VCOM
 */
#define SSD1681_CMD_SET_LUT_REG             0x32
#define SSD1681_CMD_SET_END_OPTION          0x3F
#define SSD1681_CMD_SET_GATE_VOLTAGE        0x03
#define SSD1681_CMD_SET_SRC_VOLTAGE         0x04
#define SSD1681_CMD_SET_VCOM                0x2C

/* Deliberately not defined: OTP/NVM access (0x65/0x66/0x67 read,
 * 0x6E/0x6F program, 0x71 checksum) and the read-back commands (0x1B,
 * 0x27) - OTP programming is factory calibration, and every read needs a
 * MISO line that e-paper modules do not wire. The OTP waveforms stay fully
 * usable through the load-LUT step of sequences 0xF7/0xFC. The README's
 * "Command coverage" table is the authoritative list.
 */
#define SSD1681_LUT_VS_BYTES                60
#define SSD1681_LUT_TIMING_BYTES            84
#define SSD1681_LUT_FRAME_RATE_BYTES        6
#define SSD1681_LUT_XON_BYTES               3
/* Bytes written to command 0x32 in one burst. */
#define SSD1681_LUT_REG_BYTES               (SSD1681_LUT_VS_BYTES + SSD1681_LUT_TIMING_BYTES + \
                                             SSD1681_LUT_FRAME_RATE_BYTES + SSD1681_LUT_XON_BYTES)
#define SSD1681_LUT_ANALOG_BYTES            6
/* The total (SSD1681_LUT_SIZE) is defined once in esp_lcd_panel_ssd1681.h. */
