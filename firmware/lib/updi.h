/*
 * UPDI programmer (SerialUPDI over one UART: TX through 1 kOhm and RX together on the UPDI pin, 8E2), portable.
 * The sequence follows Microchip pymcuprog 3.19 (serialupdi: link.py, readwrite.py, application.py, nvmp2.py) for
 * the NVM controller version P:2 (AVR DA). Differences: no chip erase. Only the flash pages that the image covers are
 * erased (page erase), so the EEPROM of the AVR (settings, calibration, operating hours) is kept, and a locked device
 * is refused instead of being erased.
 *
 * Sequence: double break, UPDI init, signature check, enter NVM programming (key "NVMProg "), per page: page erase,
 * page write (word access, ACKs off for the block), read back and compare, then the fuses for the settings in the
 * flash (BOOTSIZE/CODESIZE, protocol.h STORE_FUSE_*; EEPROM erase/write command like pymcuprog nvmp2.write_fuse,
 * only if they differ), leave (reset, UPDI off). The new firmware must already be in the flash when the fuses change:
 * it moves the interrupt vectors to the start of the BOOT section (firmware/avr/src/main.c).
 */
#ifndef UPDI_H
#define UPDI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "avr_image.h"

typedef struct {
    void *ctx;
    /* send n bytes and consume their echo (single-wire); false if the echo does not match */
    bool (*send)(void *ctx, const uint8_t *b, size_t n);
    /* receive exactly n bytes within timeout_ms */
    bool (*recv)(void *ctx, uint8_t *b, size_t n, uint32_t timeout_ms);
    /* double break: line low >= 24.6 ms twice (e.g. 0x00 at 300 baud 8E1), then back to the normal baud rate */
    void (*double_break)(void *ctx);
    /* optional: progress 0-100 */
    void (*progress)(void *ctx, uint8_t pct);
} updi_port;

/* device parameters (AVR128DA48, pymcuprog deviceinfo avr128da48.py) */
typedef struct {
    uint8_t signature[3];
    uint32_t flash_base;   /* flash in the UPDI address space */
    uint32_t flash_size;
    uint16_t page_size;
    uint16_t nvmctrl;
    uint16_t sigrow;
    uint16_t fuses;        /* FUSE base (WDTCFG); CODESIZE at +7, BOOTSIZE at +8 */
} updi_device;

extern const updi_device UPDI_AVR128DA48;

enum updi_result {
    UPDI_OK = 0,
    UPDI_ERR_LINK,       /* no answer from the UPDI (wiring, AVR without supply) */
    UPDI_ERR_SIGNATURE,  /* another device */
    UPDI_ERR_LOCKED,     /* lock bits set: would need a chip erase (EEPROM lost); not done automatically */
    UPDI_ERR_PROGMODE,   /* NVM programming not entered */
    UPDI_ERR_NVM,        /* NVM controller error or timeout */
    UPDI_ERR_VERIFY,     /* read back differs */
    UPDI_ERR_IMAGE,      /* image does not fit the device */
};

/* Writes the image and the fuses. The AVR is reset afterwards and starts the new firmware. */
int updi_flash(const updi_port *p, const updi_device *d, const avr_image *img);
/* Only the fuses (firmware already right, INFO_STORE_FUSES); *changed = something was written. The AVR restarts. */
int updi_set_fuses(const updi_port *p, const updi_device *d, bool *changed);
/* Is a UPDI device there? Only the UPDI link is started (no reset, the AVR keeps running) and switched off
 * again. UPDI_OK or UPDI_ERR_LINK. */
int updi_probe(const updi_port *p);
/* Restarts the AVR (reset request over UPDI, nothing else changed); e.g. to end CMD_GATEWAY_TEST. */
int updi_reset(const updi_port *p);
/* Only reads the signature (link test without changing anything; the AVR is reset afterwards). */
int updi_read_signature(const updi_port *p, const updi_device *d, uint8_t sig[3]);
const char *updi_error(int result);

#endif
