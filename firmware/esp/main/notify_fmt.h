/* Formatting for notifications, platform independent (host tests in ../test): URL encoding, Base64 for SMTP AUTH,
 * the prefilled GitHub issue link and the mail text. */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* percent-encoding for URL query values (RFC 3986 unreserved characters stay); returns length or 0 if too small */
size_t url_encode(char *out, size_t max, const char *s);
/* standard Base64 with padding; returns length or 0 if too small */
size_t base64_encode(char *out, size_t max, const uint8_t *in, size_t n);
/* https://github.com/<repo>/issues/new?title=..&body=.. ; returns length or 0 if too small */
size_t issue_link(char *out, size_t max, const char *repo, const char *title, const char *body);
/* header value: copied as is if it is plain ASCII, else one RFC 2047 encoded word =?UTF-8?B?...?= (German subjects
 * and titles); returns length or 0 if too small */
size_t header_word(char *out, size_t max, const char *s);
/* RFC 5322 message: headers (From, To, Subject (RFC 2047 if not ASCII), Date if date != NULL, MIME text/plain UTF-8) and body with CRLF line
 * ends and dot-stuffing for SMTP DATA, without the final ".". Returns length or 0. */
size_t mail_message(char *out, size_t max, const char *from, const char *to, const char *subject, const char *date,
                    const char *body);
