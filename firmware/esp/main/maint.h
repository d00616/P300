/*
 * Maintenance counters, kept on the XIAO (NVS "maint") and counted in operating hours of the unit: each counter stores
 * the operating hours of its last reset and an interval; due when hours - last >= interval. Off by default; the setup
 * of the web UI asks once whether to switch them on. Built-in items follow the maintenance list of the Pluggit manual
 * (p. 27) and the fan manufacturer; room filters (extract valves) are added by the user, one per room.
 * Each item links to a short guide in the project wiki (CONFIG_P300_WIKI_URL).
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MAINT_MAX 24
#define MAINT_NAME 32

struct cJSON;

void maint_init(void);
/* JSON array of all counters with state: [{"id","name","enabled","interval_h","last_h","due_in_h","due","wiki"},...] */
size_t maint_json(char *buf, size_t max);
/* reset one counter to the current operating hours; false if unknown id or hours not known */
bool maint_reset(const char *id);
/* apply settings: {"enable_all":true} or {"items":[{"id":..,"enabled":..,"interval_h":..,"name":..}], "add_room":"Bath",
 * "remove":"room_3"}. NULL or an error text */
const char *maint_update(const struct cJSON *o);
/* for the backup: the counters as JSON array (same format, without state) and restore */
size_t maint_backup_json(char *buf, size_t max);
bool maint_restore(const struct cJSON *arr);
/* number of due counters and the name of the one due first (for MQTT / the overview) */
int maint_due(char *first_name, size_t max);
/* bit mask of due counters (bit = index) and their names, one per line, into list */
uint64_t maint_due_mask(char *list, size_t max);
bool maint_asked(void);
/* move the reset points of all counters by d hours (the hours of the unit were corrected, e.g. a 16-bit overflow) */
void maint_shift_hours(int64_t d);
void maint_set_asked(bool enable_all);
