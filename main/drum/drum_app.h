/**
 * @file      drum_app.h
 * @brief     The drum machine application, started from app_main (main.cpp).
 *
 * Call order:
 *   drum_app_init()           after the SD card is mounted, before LVGL
 *   drum_app_create_screen()  once LVGL is up, with the LVGL lock held
 *   drum_app_start()          last: starts the panel, controls, bank loader
 *                             and the beat
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/** Sequencer, audio engine, sample index and front panel. */
void drum_app_init(void);

/** Build the drum machine screen. Must be called with the LVGL lock held. */
void drum_app_create_screen(void);

/** Start the panel callbacks, background tasks and playback. */
void drum_app_start(void);

#ifdef __cplusplus
}
#endif
