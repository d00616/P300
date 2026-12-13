/*
 * Update job: the contract between the XIAO main firmware and the small update firmware (firmware/updater).
 *
 * The XIAO has 4 MB of flash. Instead of two full application slots there is one large slot for the main firmware
 * (ota_0) and a small one for the update firmware (ota_1), which can only download. The main firmware decides
 * everything: it checks the signed release manifest, writes this job into NVS (namespace "upd", key "job") and
 * restarts into the update firmware. That one loads the image, compares the checksum of the job and starts it.
 * No signature check and no certificate check there: the SHA-256 of the job pins the content.
 *
 * States:
 *   UPD_IDLE      nothing to do. The update firmware starts the main firmware (or repairs it from "previous" if the
 *                 image is damaged).
 *   UPD_INSTALL   load "target" into ota_0, then UPD_PENDING and start it.
 *   UPD_PENDING   the new main firmware is on trial. It sets UPD_IDLE when its check of the unit passed. If the
 *                 update firmware starts in this state, the main firmware did not survive (crash, or the bootloader
 *                 gave up on it): like UPD_ROLLBACK. Exception: the reset was a power failure. Then the new firmware
 *                 is simply started again (at most 3 times), it is not to blame.
 *   UPD_ROLLBACK  set by the main firmware when its check failed: load "previous" again, note the failed version in
 *                 "bad", then UPD_IDLE.
 * "dirty" is set as soon as ota_0 is being overwritten: from then on there is no working main firmware and the
 * update firmware keeps trying (target first, then previous) instead of giving up.
 */
#ifndef UPDATE_JOB_H
#define UPDATE_JOB_H

#include <stdint.h>

#define UPD_NVS_NAMESPACE "upd"
#define UPD_NVS_KEY "job"
#define UPD_MAGIC 0x314A5550u /* "UPJ1" */

enum { UPD_IDLE = 0, UPD_INSTALL = 1, UPD_PENDING = 2, UPD_ROLLBACK = 3 };

#define UPD_HAVE_SIZE 0x01
#define UPD_HAVE_SHA_FILE 0x02 /* SHA-256 over the downloaded file (from the signed manifest) */
#define UPD_HAVE_SHA_IMAGE 0x04 /* digest the image carries (esp_partition_get_sha256): known for a running image */

typedef struct {
    char tag[32];           /* version, e.g. v4.0.1; "" = none */
    char url[200];
    uint32_t size;
    uint8_t sha_file[32];
    uint8_t sha_image[32];
    uint8_t have;           /* UPD_HAVE_* */
} upd_image;

typedef struct {
    uint32_t magic;
    uint8_t state;          /* UPD_* */
    uint8_t dirty;          /* ota_0 is (partly) overwritten */
    uint8_t tries;          /* failed downloads of the current step */
    uint8_t gateway;        /* 1: pass the bytes between remote control and original mainboard while updating */
    uint8_t boots;          /* UPD_PENDING: starts of the new firmware repeated after a power failure */
    uint8_t ant_external;   /* antenna switch of the XIAO: 1 = external antenna (as in the main firmware) */
    int8_t ant_enable, ant_select; /* its GPIOs (enable active low, select high = external), -1 = none */
    int8_t fb_tx, fb_rx, mb_tx, mb_rx; /* GPIOs of the two gateway UARTs (4800 8N1) */
    upd_image target, previous;
    char bad[32];           /* version that was rolled back; the main firmware takes it over and clears it */
    char error[80];         /* last error of the update firmware, shown in the web UI */
} upd_job;

#endif
