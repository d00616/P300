/* Small JSON helpers without dependencies (also used by the host tests) */
#pragma once

#include <stddef.h>
#include <stdint.h>

/* string content with quotes, backslashes and control characters escaped (no surrounding quotes) */
void json_esc(char *out, size_t max, const char *s);
/* lower case hex of n bytes, out >= 2n + 1 */
void hex_str(char *out, const uint8_t *b, size_t n);
/* hex string -> bytes; returns the number of bytes, -1 on a bad character or odd length or more than max */
int hex_parse(const char *s, uint8_t *out, size_t max);
