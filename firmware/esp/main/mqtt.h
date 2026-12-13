/* MQTT with Home Assistant Discovery (ha.c). Active when a broker URI is set in the settings. */
#pragma once

#include <stdbool.h>

void mqtt_start(void);
bool mqtt_connected(void);
void mqtt_publish_update(void); /* firmware versions changed (update.c) */
void mqtt_state_changed(void);  /* publish the state at the next cycle (1.5 s) even if unchanged */
#include "ha.h"
bool ha_apply(const ha_action *a); /* command of Home Assistant or of POST /api/set (not the update install) */
