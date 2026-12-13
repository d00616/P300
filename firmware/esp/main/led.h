/*
 * User LED of the XIAO (next to the USB-C socket; menuconfig P300_LED_GPIO, active low). Shows the steps of a
 * migration, so the module can be switched off and moved without looking at the web UI:
 *
 *   gateway mode (original mainboard), until the setup assistant is finished:
 *     short flash every 2 s   the original mainboard does not answer (wiring, unit off)
 *     blinking 2 per second   reading / storing the data of the original: do not switch off yet
 *     on                      data of the original stored as backup version: the XIAO may be switched off and moved
 *                             (stays on when the unit is switched off first)
 *   mainboard mode (new mainboard):
 *     fast blinking           controller (AVR) is being flashed or the stored settings are written: do not switch off
 *     on (10 min)             migration done (settings of the original / the backup are in the controller)
 *     double flash every 2 s  flashing or restoring failed (details in the web UI)
 *   both modes:
 *     off                     normal operation
 *     on while BOOT is held   10 s reached: release to reset Wi-Fi and tokens (button.h), then 3 blinks
 */
#pragma once

#include <stdbool.h>

void led_start(void);
/* BOOT button: -1 = back to the pattern of the state, 0 = off, 1 = on */
void led_override(int on);
