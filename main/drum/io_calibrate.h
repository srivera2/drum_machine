/**
 * @file      io_calibrate.h
 * @brief     Interactive wiring calibration over the USB serial console.
 *
 * Finds every PCF8575 (0x20-0x27) and ADS1115 (0x48-0x4B) on the external bus,
 * then walks through the controls one at a time:
 *   16 buttons -> 4 function buttons -> 2 x 8-position switch -> 4 sliders -> 4 pots -> 16 LEDs
 * and prints a ready-to-paste io_map.h (also saved to /sdcard/io_map.h).
 * Ends in a live test: pressing button N lights LED N, analog values print.
 *
 * Enable with CONFIG_DRUM_IO_CALIBRATION, flash, then `idf.py monitor`.
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/** Start the calibration task. Call after sd_card_init(); normal startup should stop here. */
void io_calibrate_run(void);

#ifdef __cplusplus
}
#endif
