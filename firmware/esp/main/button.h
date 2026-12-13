/*
 * BOOT button of the XIAO (both modes): held for BUTTON_RESET_MS while the firmware runs, the LED lights up; on
 * release Wi-Fi and all API tokens are deleted and the module restarts into the setup access point. Backup versions,
 * the capture (storage partition) and the other settings stay; a backup can be restored in the setup.
 * Pressing the button during power-up starts the ROM download mode instead (flashing over USB), as always.
 */
#pragma once

#define BUTTON_RESET_MS 10000

void button_start(void);
