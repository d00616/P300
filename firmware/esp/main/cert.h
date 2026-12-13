/*
 * TLS certificate of the web server (NVS namespace "tls"). Two sources:
 *
 *  - Own CA of this device (default): an EC P-256 CA key is created on the device and never leaves it. The CA
 *    certificate carries critical name constraints: it can only vouch for the DNS names of this device
 *    (<host>.local, <host>, and the optional extra name of the settings) and for no IP address. Importing it into a
 *    browser or operating system therefore trusts this device only, nothing else. The server certificate is issued
 *    by that CA for 90 days and renewed by the device itself 30 days before it ends (cert_renew_due()), so its
 *    lifetime stays below the limits browsers put on server certificates.
 *  - A certificate uploaded with POST /api/cert (e.g. by an own server after each ACME renewal). It is used as it
 *    is and never renewed by the device.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>

/* PEM strings (zero terminated) of the server certificate and its key; issues one from the own CA (and creates the
 * CA) if none is stored. Caller frees both. false if none is available. */
bool cert_get(char **cert, size_t *cert_len, char **key, size_t *key_len);
/* checks that both parse and belong together, then stores them; NULL or an error text */
const char *cert_set(const char *cert_pem, const char *key_pem);
/* forget an uploaded certificate: back to certificates of the own CA (the CA is kept) */
void cert_clear(void);

/* CA certificate (PEM) for the import into browsers; creates the CA if there is none. Caller frees. */
char *cert_ca_pem(void);
/* new CA and server certificate (after the extra host name changed, or if the CA key may be known to others).
 * The old CA certificate has to be removed from the browsers. NULL or an error text. */
const char *cert_new_ca(void);
/* true if the server certificate of the own CA should be issued again: fewer than 30 days left (with valid time),
 * or it was issued while the clock was not set. Always false with an uploaded certificate. */
bool cert_renew_due(void);
/* issues a new server certificate from the own CA; NULL or an error text */
const char *cert_issue(void);
/* {"own":false,"ca":true,"names":"a,b","names_changed":false,"not_after":1790000000,"ca_sha256":"AB:CD:..."} */
size_t cert_info_json(char *buf, size_t max);
