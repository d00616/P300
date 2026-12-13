/*
 * Home Assistant MQTT Discovery and the state JSON (also used by GET /api/status). Platform independent, host
 * tests in ../test. Topics:
 *   <prefix>/<component>/<node>/<key>/config   discovery (retained)
 *   <node>/state                                state JSON (all values)
 *   <node>/availability                         online / offline (last will)
 *   <node>/set/<key>                            commands
 *   <node>/update                               firmware versions for the HA update entity
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "device.h"

typedef struct {
    const char *prefix;   /* discovery prefix, e.g. "homeassistant" */
    const char *node;     /* unique node id, e.g. "p300_a1b2c3" (also the topic root) */
    const char *name;     /* device name */
    const char *fw;       /* firmware version */
    const char *model;    /* "P300 V4 mainboard" / "P300 gateway" */
    bool avr;             /* AVR mode: also the entities of the sensor ports, demand mode, bypass settings */
} ha_device;

enum { HA_ACT_NONE = 0, HA_ACT_LEVEL, HA_ACT_REG, HA_ACT_INSTALL_UPDATE, HA_ACT_CO2_FRC,
       HA_ACT_CTRL, /* stored switch of an automatic function: reg = CTRL_F_* bit, value = on */
       HA_ACT_UNIT,       /* AVR setting: ukey (device_setup_apply "unit" key) = num */
       HA_ACT_CO2_TARGET, /* runtime CO2 target: num ppm, 0 off, 0xFFFF profile */
       HA_ACT_FLOW,       /* Home Assistant control: num m3/h, -1 = the flow running now, 0xFFFF = end */
       HA_ACT_KINDLE };   /* kindling aid: value 1 start, 0 stop */

typedef struct {
    uint8_t kind;
    uint16_t reg;   /* HA_ACT_REG: byte address of the register model of the original */
    uint8_t value;  /* level 0-4 or register value */
    int32_t num;
    const char *ukey;
} ha_action;

int ha_entity_count(void);
/* topic and payload of the discovery message of entity i (0 .. count-1); false if a buffer is too small. An empty
 * payload removes the entity (not available in this mode, or gone with this firmware): publish it retained. */
bool ha_discovery(const ha_device *d, int i, char *topic, size_t tmax, char *payload, size_t pmax);
/* values that do not come from the unit (maintenance counters of the XIAO) */
typedef struct {
    int maint_due;          /* number of due maintenance counters */
    const char *maint_next; /* name of the counter due first, "" if none */
} ha_extra;

/* state JSON (object with braces); x may be NULL */
size_t ha_state_json(const device_status *s, const ha_extra *x, char *buf, size_t max);
const char *ha_state_text(uint8_t reg26);
/* calibration as text: "none", "failed", "ok" or, while one runs, e.g. "running: high point, regulating" */
const char *ha_cal_text(const device_status *s, char *b, size_t n);
/* command on <node>/set/<key>; false for an unknown key or a bad value */
bool ha_command(const char *key, const char *payload, size_t len, ha_action *a);
