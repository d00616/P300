/* Notifications by e-mail and webhook (ntfy or JSON) (notify.c) */
#pragma once

#include <stdbool.h>
#include <stddef.h>

struct cJSON;

void notify_init(void);
void notify_start(void);
size_t notify_json(char *buf, size_t max, bool secrets);
const char *notify_set(const struct cJSON *o); /* NULL or an error text */
const char *notify_test(void);                /* test message on every enabled channel; NULL or the error */
