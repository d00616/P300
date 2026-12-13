/*
 * API tokens with permissions. A token is shown once at creation; the ESP keeps only its SHA-256 hash (NVS).
 * Used as "Authorization: Bearer <token>" by the web UI, scripts and servers.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define AUTH_READ 0x01    /* status, measurements, history */
#define AUTH_CONTROL 0x02 /* level, bypass mode, summer, fireplace, start calibration */
#define AUTH_CONFIG 0x04  /* settings, timer programs, bypass limits */
#define AUTH_ADMIN 0x08   /* backup/restore, updates, network, MQTT, tokens, certificate */
#define AUTH_ALL 0x0F

#define AUTH_TOKENS 8
#define AUTH_NAME 24
#define AUTH_TOKEN_CHARS 43 /* 32 random bytes, base64url without padding */

void auth_init(void);
bool auth_setup_open(void);  /* no token exists yet: the first admin token may be created without login */
/* Scopes of a presented token, 0 if unknown */
uint8_t auth_check(const char *token);
/* Creates a token; out gets the token text (AUTH_TOKEN_CHARS + 1). false if all slots are used. */
bool auth_create(const char *name, uint8_t scopes, char *out);
bool auth_delete(uint8_t slot);
/* JSON array of the tokens (name, scopes, slot), without secrets */
size_t auth_list_json(char *buf, size_t max);
/* Token hashes for the backup file (hex), so tokens keep working after a module change */
size_t auth_backup_json(char *buf, size_t max);
struct cJSON;
/* Replaces all tokens with those of a backup (array of {name, scopes, sha256}). */
bool auth_restore_json(const struct cJSON *arr);
void auth_reset(void);       /* long button press: delete all tokens */
