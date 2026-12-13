/*
 * Settings of the XIAO itself (NVS namespace "cfg"). The settings of the unit live in the AVR / the original board.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { UPDATE_OFF = 0, UPDATE_NOTIFY = 1, UPDATE_AUTO = 2 };
enum { UPDATE_FROST_POSTPONE = 0, UPDATE_FROST_INSTALL = 1 }; /* install: without the calibration as test */
#define UPDATE_HOUR_BEFORE_CAL 255 /* update_hour: one hour before the weekly calibration (default) */

/* Stored as one blob: append new fields at the end only (settings.c reads shorter blobs of older firmware). */
typedef struct {
    char name[32];          /* device name in HA and the web UI */
    char tz[48];            /* POSIX time zone, default Central Europe */
    char ntp[64];           /* NTP server */
    char mqtt_uri[128];     /* e.g. mqtt://homeassistant.local:1883 or mqtts://...; empty = MQTT off */
    char mqtt_user[64];
    char mqtt_pass[64];
    char ha_prefix[32];     /* HA discovery prefix, default "homeassistant" */
    uint8_t update_mode;    /* UPDATE_* */
    uint8_t update_hour;    /* 0-23 local hour, or UPDATE_HOUR_BEFORE_CAL */
    bool allow_unsigned;    /* accept unsigned firmware uploads (own builds) */
    bool https;             /* web server with TLS (certificate: cert.c) */
    bool wizard_done;       /* the setup assistant of the web UI was finished */
    char host_extra[64];    /* further DNS name of this device for the TLS certificate (e.g. p300.fritz.box); the own
                             * CA is limited to <host>.local, <host> and this name, so changing it needs a new CA */
    bool zigbee;            /* Zigbee end device (only in builds with Zigbee, see /api/info "zigbee") */
    uint16_t zigbee_items16; /* before 03.12.2026: ZB_ITEM_* (16 bit); kept for the layout, written with the low 16
                              * bits so that an older firmware (rollback) still reads the selection */
    uint8_t update_frost;   /* UPDATE_FROST_*: automatic update while the calibration cannot run (frost) */
    uint8_t antenna;        /* 0 = antenna on the XIAO, 1 = external antenna on the U.FL socket (Wi-Fi and Zigbee) */
    uint32_t zigbee_items;  /* ZB_ITEM_* published over Zigbee (32 bit since 03.12.2026; older blobs: zigbee_items16) */
    uint8_t hours_wraps;    /* overflows of the 16-bit operating hours of the original (Reg 45/46, 65 536 h each):
                             * added in gateway mode and at the migration into the AVR (32 bit) */
    uint8_t zigbee_tsrc;    /* temperature on the Zigbee endpoints T1-T4, 2 bits each (T1 lowest): 0 SHT45 at that
                             * place if there is one, else NTC (default); 1 NTC; 2 measuring point of the unit */
} app_settings;

/* elements published over Zigbee (settings zigbee_items) */
#define ZB_ITEM_FAN 0x00000001u     /* fan mode off / level 1-3 */
#define ZB_ITEM_1F 0x00000002u      /* switch "1F" (moisture protection) */
#define ZB_ITEM_TEMPS 0x00000004u   /* T1-T4 */
#define ZB_ITEM_AIR 0x00000008u     /* humidity of the SHT45 at T1-T4 (endpoints 3-6) */
#define ZB_ITEM_SUMMER 0x00000010u  /* switch summer mode */
#define ZB_ITEM_FIREPLACE 0x00000020u /* switch kindling aid (AVR, endpoint 38): extract off, overpressure */
#define ZB_ITEM_CALIBRATE 0x00000040u /* switch: start a calibration */
#define ZB_ITEM_FILTER 0x00000080u  /* filter state, switch "filter changed" */
#define ZB_ITEM_BYPASS 0x00000100u  /* bypass goal, T max / T min, dew point check (AVR) */
#define ZB_ITEM_FAULTS 0x00000200u  /* error code as on the remote control (Analog Input, endpoint 15) */
#define ZB_ITEM_FLOWS 0x00000400u  /* air flows extract / supply (Flow Measurement) */
#define ZB_ITEM_RPM 0x00000800u    /* fan speeds extract / supply (Analog Input, rpm) */
#define ZB_ITEM_HEAT_RECOVERY 0x00001000u /* heat recovery supply / extract side (Analog Input, %) */
#define ZB_ITEM_CO2 0x00002000u    /* CO2 of the SCD41 at its place T1-T4 (the control sensor with its corrected value) */
#define ZB_ITEM_PM 0x00004000u     /* particulate matter PM2.5 of the SPS30 at its place T1-T4 */
#define ZB_ITEM_DEMAND 0x00008000u /* switch demand mode, CO2 target (AVR) */
#define ZB_ITEM_HACTRL 0x00010000u /* switch + flow number: Home Assistant sets the flow (AVR) */
#define ZB_ITEM_GAS 0x00020000u    /* VOC / NOx index of the SGP41 at its place T1-T4 (Analog Input, endpoints 30-37) */
#define ZB_ITEM_ALL 0x0003FFFFu   /* bits 18-31 free */
#define ZB_ITEM_DEFAULT (ZB_ITEM_FAN | ZB_ITEM_1F | ZB_ITEM_TEMPS | ZB_ITEM_AIR | ZB_ITEM_FILTER | ZB_ITEM_CO2 | ZB_ITEM_PM | \
                         ZB_ITEM_GAS)

void settings_init(void);
const app_settings *settings(void);
/* Copy, change, store: */
void settings_get(app_settings *out);
bool settings_set(const app_settings *in);
/* JSON members of all settings; secrets (MQTT password) only if with_secrets */
size_t settings_json(char *buf, size_t max, bool with_secrets);
/* Apply a cJSON object (fields as in settings_json). Unknown fields are ignored. Returns false on a bad value. */
struct cJSON;
bool settings_from_json(const struct cJSON *obj);
