/*
 * Firmware updates of the XIAO (the AVR firmware is embedded in its image). The XIAO has one slot for this firmware
 * and a small update firmware that can only download (../updater, ../lib/update_job.h):
 *   - This firmware fetches p300-manifest.txt + .sig from the GitHub releases of CONFIG_P300_UPDATE_REPO and checks
 *     the signature (ECDSA P-256) with the public key built in (main/update_key.pem).
 *   - To install it writes an update job (address, size and SHA-256 of the new image; address and digest of the
 *     running one) and restarts into the update firmware, which loads the image and compares the checksum.
 *   - The new firmware is on trial until its check of the unit passed (selftest.h). If it fails or does not start,
 *     the update firmware loads the previous version again and that version is blocked for automatic updates. It
 *     can be installed again with the button of the web UI.
 *   - Own builds: installation from an address (URL) with "allow unsigned", optional SHA-256.
 * Automatic: check daily; mode notify shows the new version (web UI, HA update entity), mode auto installs it in the
 * set hour, never during a calibration.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>

#include "update_job.h"

void update_start(void);
bool update_check_async(void);
bool update_install_async(void);                   /* also a version that was rolled back before */
const char *update_install_url(const char *url, const char *sha256_hex); /* NULL (restart follows) or an error */
size_t update_status_json(char *buf, size_t max);  /* {"installed":..,"latest":..,"state":..,"error":..} */
size_t update_ha_json(char *buf, size_t max);      /* HA update entity */
bool update_key_present(void);
bool update_updater_present(void);                 /* the update firmware is in its partition */
bool update_job_load(upd_job *j);                  /* false: none stored (j is initialised empty) */
bool update_job_save(const upd_job *j);
