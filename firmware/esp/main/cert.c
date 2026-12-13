#include "cert.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "mbedtls/asn1.h"
#include "mbedtls/base64.h"
#include "mbedtls/ctr_drbg.h"
#include "mbedtls/ecp.h"
#include "mbedtls/entropy.h"
#include "mbedtls/oid.h"
#include "mbedtls/pk.h"
#include "mbedtls/sha256.h"
#include "mbedtls/x509_crt.h"
#include "net.h"
#include "nvs.h"
#include "settings.h"

static const char *TAG = "cert";

#define LEAF_DAYS 90           /* lifetime of a server certificate of the own CA */
#define RENEW_DAYS 30          /* issue the next one when fewer days are left */
#define NO_TIME_DAYS 825       /* lifetime if the clock is not set (no NTP): it could not be renewed on time otherwise */
#define BUILD_EPOCH 1767225600 /* 2026-01-01: lower limit for "the clock is set" */
#define PEM_MAX 2048
#define MAX_NAMES 3

/* ---------------------------------------------------------------- storage */
static char *load(nvs_handle_t h, const char *k, size_t *len)
{
    size_t n = 0;
    if (nvs_get_blob(h, k, NULL, &n) != ESP_OK || !n)
        return NULL;
    char *b = malloc(n + 1);
    if (b && nvs_get_blob(h, k, b, &n) == ESP_OK) {
        b[n] = 0;
        if (len)
            *len = n + 1; /* the TLS stack wants the length including the terminating zero */
        return b;
    }
    free(b);
    return NULL;
}

static char *load_key(const char *k)
{
    nvs_handle_t h;
    if (nvs_open("tls", NVS_READONLY, &h) != ESP_OK)
        return NULL;
    char *b = load(h, k, NULL);
    nvs_close(h);
    return b;
}

static bool put(nvs_handle_t h, const char *k, const char *v) { return nvs_set_blob(h, k, v, strlen(v)) == ESP_OK; }

static bool is_own(void)
{
    nvs_handle_t h;
    uint8_t own = 0;
    if (nvs_open("tls", NVS_READONLY, &h) != ESP_OK)
        return false;
    nvs_get_u8(h, "own", &own);
    nvs_close(h);
    return own != 0;
}

/* ---------------------------------------------------------------- names */
/* DNS names of this device, comma separated: "<host>.local,<host>[,<extra>]" */
static void names_now(char *out, size_t max)
{
    const char *extra = settings()->host_extra;
    snprintf(out, max, "%s.local,%s%s%s", net_host(), net_host(), extra[0] ? "," : "", extra);
}

static int split_names(char *list, const char *name[MAX_NAMES])
{
    int n = 0;
    for (char *save = NULL, *p = strtok_r(list, ",", &save); p && n < MAX_NAMES; p = strtok_r(NULL, ",", &save))
        name[n++] = p;
    return n;
}

/* ---------------------------------------------------------------- DER for the name constraints */
static size_t der_hdr(uint8_t *out, uint8_t tag, size_t len)
{
    out[0] = tag;
    if (len < 128) {
        out[1] = (uint8_t)len;
        return 2;
    }
    out[1] = 0x81; /* all lengths here are below 256 */
    out[2] = (uint8_t)len;
    return 3;
}

/* NameConstraints ::= SEQUENCE { permittedSubtrees [0] { dNSName ... }, excludedSubtrees [1] { all IPv4, all IPv6 } }
 * (RFC 5280, 4.2.1.10). Only the given DNS names (and names below them) are allowed, no IP address at all. */
static size_t name_constraints(uint8_t *out, size_t max, const char *name[], int n)
{
    uint8_t perm[200], tmp[210];
    size_t pl = 0;
    for (int i = 0; i < n; i++) {
        size_t l = strlen(name[i]);
        if (l > 60 || pl + l + 4 > sizeof perm)
            return 0;
        perm[pl++] = 0x30; /* GeneralSubtree */
        perm[pl++] = (uint8_t)(l + 2);
        perm[pl++] = 0x82; /* [2] dNSName */
        perm[pl++] = (uint8_t)l;
        memcpy(perm + pl, name[i], l);
        pl += l;
    }
    uint8_t excl[50] = {0xA1, 48,          /* [1] excludedSubtrees */
                        0x30, 10, 0x87, 8}; /* iPAddress 0.0.0.0/0: 4 address + 4 mask bytes, all zero */
    excl[14] = 0x30;                       /* iPAddress ::/0: 16 + 16 bytes, all zero */
    excl[15] = 34;
    excl[16] = 0x87;
    excl[17] = 32;
    size_t tl = der_hdr(tmp, 0xA0, pl); /* [0] permittedSubtrees */
    memcpy(tmp + tl, perm, pl);
    tl += pl;
    if (tl + sizeof excl + 3 > max || tl + sizeof excl > 255)
        return 0;
    size_t o = der_hdr(out, 0x30, tl + sizeof excl);
    memcpy(out + o, tmp, tl);
    o += tl;
    memcpy(out + o, excl, sizeof excl);
    return o + sizeof excl;
}

/* ---------------------------------------------------------------- generation (needs a large stack: run_big) */
typedef struct {
    mbedtls_entropy_context ent;
    mbedtls_ctr_drbg_context drbg;
} rnd;

static int rng(void *ctx, unsigned char *out, size_t len) { return mbedtls_ctr_drbg_random(ctx, out, len); }

static bool rnd_init(rnd *r)
{
    mbedtls_entropy_init(&r->ent);
    mbedtls_ctr_drbg_init(&r->drbg);
    return mbedtls_ctr_drbg_seed(&r->drbg, mbedtls_entropy_func, &r->ent, (const unsigned char *)"p300", 4) == 0;
}

static void rnd_free(rnd *r)
{
    mbedtls_ctr_drbg_free(&r->drbg);
    mbedtls_entropy_free(&r->ent);
}

static void stamp(char out[15], time_t t)
{
    struct tm g;
    gmtime_r(&t, &g);
    strftime(out, 15, "%Y%m%d%H%M%S", &g);
}

static bool common(mbedtls_x509write_cert *crt, rnd *r, const char *subject, const char *issuer, mbedtls_pk_context *subj,
                   mbedtls_pk_context *iss, const char *from, const char *to)
{
    unsigned char serial[12];
    if (mbedtls_ctr_drbg_random(&r->drbg, serial, sizeof serial))
        return false;
    serial[0] = (unsigned char)((serial[0] & 0x7F) | 0x01); /* positive, no leading zero */
    mbedtls_x509write_crt_set_version(crt, MBEDTLS_X509_CRT_VERSION_3);
    mbedtls_x509write_crt_set_md_alg(crt, MBEDTLS_MD_SHA256);
    mbedtls_x509write_crt_set_subject_key(crt, subj);
    mbedtls_x509write_crt_set_issuer_key(crt, iss);
    return !mbedtls_x509write_crt_set_serial_raw(crt, serial, sizeof serial) &&
           !mbedtls_x509write_crt_set_subject_name(crt, subject) && !mbedtls_x509write_crt_set_issuer_name(crt, issuer) &&
           !mbedtls_x509write_crt_set_validity(crt, from, to) && !mbedtls_x509write_crt_set_subject_key_identifier(crt) &&
           !mbedtls_x509write_crt_set_authority_key_identifier(crt);
}

static void ca_subject(char *out, size_t max) { snprintf(out, max, "CN=P300 %s CA,O=P300", net_host()); }

/* creates CA key and certificate for the current names of the device */
static const char *make_ca(void)
{
    rnd r;
    mbedtls_pk_context pk;
    mbedtls_x509write_cert crt;
    mbedtls_pk_init(&pk);
    mbedtls_x509write_crt_init(&crt);
    char *cpem = malloc(PEM_MAX), *kpem = malloc(512);
    const char *err = "cannot create the CA";
    char subject[80], names[160], list[160];
    const char *name[MAX_NAMES];
    uint8_t nc[260];
    ca_subject(subject, sizeof subject);
    names_now(names, sizeof names);
    snprintf(list, sizeof list, "%s", names);
    int n = split_names(list, name);
    size_t ncl = name_constraints(nc, sizeof nc, name, n);
    bool seeded = rnd_init(&r);
    if (!cpem || !kpem || !ncl || !seeded)
        goto out;
    if (mbedtls_pk_setup(&pk, mbedtls_pk_info_from_type(MBEDTLS_PK_ECKEY)) ||
        mbedtls_ecp_gen_key(MBEDTLS_ECP_DP_SECP256R1, mbedtls_pk_ec(pk), rng, &r.drbg) ||
        !common(&crt, &r, subject, subject, &pk, &pk, "20260101000000", "20451231235959") ||
        mbedtls_x509write_crt_set_basic_constraints(&crt, 1, 0) || /* CA, no further CA below it */
        mbedtls_x509write_crt_set_key_usage(&crt, MBEDTLS_X509_KU_KEY_CERT_SIGN | MBEDTLS_X509_KU_CRL_SIGN) ||
        mbedtls_x509write_crt_set_extension(&crt, MBEDTLS_OID_NAME_CONSTRAINTS,
                                            MBEDTLS_OID_SIZE(MBEDTLS_OID_NAME_CONSTRAINTS), 1, nc, ncl) ||
        mbedtls_x509write_crt_pem(&crt, (unsigned char *)cpem, PEM_MAX, rng, &r.drbg) ||
        mbedtls_pk_write_key_pem(&pk, (unsigned char *)kpem, 512))
        goto out;
    nvs_handle_t h;
    if (nvs_open("tls", NVS_READWRITE, &h) == ESP_OK) {
        if (put(h, "ca_crt", cpem) && put(h, "ca_key", kpem) && put(h, "ca_names", names) && nvs_commit(h) == ESP_OK)
            err = NULL;
        nvs_close(h);
    }
    if (!err)
        ESP_LOGI(TAG, "CA created, limited to %s", names);
out:
    free(cpem);
    free(kpem);
    mbedtls_x509write_crt_free(&crt);
    mbedtls_pk_free(&pk);
    rnd_free(&r);
    return err;
}

/* server certificate for the names the CA was created for */
static const char *make_leaf(void)
{
    char *ca_key = load_key("ca_key"), *names = load_key("ca_names");
    if (!ca_key || !names) {
        free(ca_key);
        free(names);
        const char *e = make_ca();
        if (e)
            return e;
        ca_key = load_key("ca_key");
        names = load_key("ca_names");
        if (!ca_key || !names) {
            free(ca_key);
            free(names);
            return "CA not readable";
        }
    }
    rnd r;
    mbedtls_pk_context pk, ca;
    mbedtls_x509write_cert crt;
    mbedtls_pk_init(&pk);
    mbedtls_pk_init(&ca);
    mbedtls_x509write_crt_init(&crt);
    char *cpem = malloc(PEM_MAX), *kpem = malloc(512);
    const char *err = "cannot issue the certificate";
    char subject[80], issuer[80], list[160], from[15], to[15];
    const char *name[MAX_NAMES];
    snprintf(list, sizeof list, "%s", names);
    int n = split_names(list, name);
    mbedtls_x509_san_list san[MAX_NAMES];
    memset(san, 0, sizeof san);
    for (int i = 0; i < n; i++) {
        san[i].node.type = MBEDTLS_X509_SAN_DNS_NAME;
        san[i].node.san.unstructured_name.p = (unsigned char *)name[i];
        san[i].node.san.unstructured_name.len = strlen(name[i]);
        san[i].next = i + 1 < n ? &san[i + 1] : NULL;
    }
    mbedtls_asn1_sequence eku;
    memset(&eku, 0, sizeof eku);
    eku.buf.tag = MBEDTLS_ASN1_OID;
    eku.buf.len = MBEDTLS_OID_SIZE(MBEDTLS_OID_SERVER_AUTH);
    eku.buf.p = (unsigned char *)MBEDTLS_OID_SERVER_AUTH;
    time_t now = time(NULL);
    bool clock = now > BUILD_EPOCH;
    if (!clock)
        now = BUILD_EPOCH;
    time_t end = now + (time_t)(clock ? LEAF_DAYS : NO_TIME_DAYS) * 86400;
    stamp(from, now - 86400); /* one day back: the clocks of the clients may be behind */
    stamp(to, end);
    snprintf(subject, sizeof subject, "CN=%s,O=P300", n ? name[0] : "p300.local");
    ca_subject(issuer, sizeof issuer);
    bool seeded = rnd_init(&r);
    if (!cpem || !kpem || !n || !seeded)
        goto out;
    if (mbedtls_pk_parse_key(&ca, (const unsigned char *)ca_key, strlen(ca_key) + 1, NULL, 0, rng, &r.drbg) ||
        mbedtls_pk_setup(&pk, mbedtls_pk_info_from_type(MBEDTLS_PK_ECKEY)) ||
        mbedtls_ecp_gen_key(MBEDTLS_ECP_DP_SECP256R1, mbedtls_pk_ec(pk), rng, &r.drbg) ||
        !common(&crt, &r, subject, issuer, &pk, &ca, from, to) ||
        mbedtls_x509write_crt_set_basic_constraints(&crt, 0, -1) ||
        mbedtls_x509write_crt_set_key_usage(&crt, MBEDTLS_X509_KU_DIGITAL_SIGNATURE) ||
        mbedtls_x509write_crt_set_ext_key_usage(&crt, &eku) ||
        mbedtls_x509write_crt_set_subject_alternative_name(&crt, san) ||
        mbedtls_x509write_crt_pem(&crt, (unsigned char *)cpem, PEM_MAX, rng, &r.drbg) ||
        mbedtls_pk_write_key_pem(&pk, (unsigned char *)kpem, 512))
        goto out;
    nvs_handle_t h;
    if (nvs_open("tls", NVS_READWRITE, &h) == ESP_OK) {
        if (put(h, "cert", cpem) && put(h, "key", kpem) && nvs_set_u8(h, "own", 0) == ESP_OK &&
            nvs_set_i64(h, "exp", clock ? (int64_t)end : 0) == ESP_OK && nvs_commit(h) == ESP_OK)
            err = NULL;
        nvs_close(h);
    }
    if (!err)
        ESP_LOGI(TAG, "server certificate for %s issued, valid until %s UTC%s", names, to,
                 clock ? "" : " (clock not set: long lifetime, replaced once the time is known)");
out:
    free(cpem);
    free(kpem);
    free(ca_key);
    free(names);
    mbedtls_x509write_crt_free(&crt);
    mbedtls_pk_free(&pk);
    mbedtls_pk_free(&ca);
    rnd_free(&r);
    return err;
}

/* key generation and signing need more stack than the main task or the web server have */
typedef struct {
    const char *(*fn)(void);
    const char *result;
    SemaphoreHandle_t done;
} big_job;

static void big_task(void *arg)
{
    big_job *j = arg;
    j->result = j->fn();
    xSemaphoreGive(j->done);
    vTaskDelete(NULL);
}

static const char *run_big(const char *(*fn)(void))
{
    big_job j = {fn, "no memory", xSemaphoreCreateBinary()};
    if (!j.done)
        return j.result;
    if (xTaskCreate(big_task, "cert", 12288, &j, 5, NULL) == pdPASS)
        xSemaphoreTake(j.done, portMAX_DELAY);
    vSemaphoreDelete(j.done);
    return j.result;
}

/* ---------------------------------------------------------------- API */
const char *cert_issue(void) { return run_big(make_leaf); }

static const char *new_ca(void)
{
    const char *e = make_ca();
    return e ? e : make_leaf();
}

const char *cert_new_ca(void)
{
    if (is_own())
        return "an uploaded certificate is in use: remove it first";
    return run_big(new_ca);
}

bool cert_get(char **cert, size_t *cl, char **key, size_t *kl)
{
    for (int attempt = 0; attempt < 2; attempt++) {
        nvs_handle_t h;
        if (nvs_open("tls", NVS_READONLY, &h) == ESP_OK) {
            *cert = load(h, "cert", cl);
            *key = load(h, "key", kl);
            nvs_close(h);
            if (*cert && *key)
                return true;
            free(*cert);
            free(*key);
        }
        if (attempt || cert_issue())
            break;
    }
    *cert = *key = NULL;
    return false;
}

static const char *ca_only(void) { return make_ca(); }

char *cert_ca_pem(void)
{
    char *c = load_key("ca_crt");
    if (!c && !is_own() && !run_big(ca_only))
        c = load_key("ca_crt");
    return c;
}

bool cert_renew_due(void)
{
    if (is_own())
        return false;
    nvs_handle_t h;
    if (nvs_open("tls", NVS_READONLY, &h) != ESP_OK)
        return false;
    int64_t exp = -1;
    bool have = nvs_get_i64(h, "exp", &exp) == ESP_OK;
    nvs_close(h);
    if (!have)
        return false; /* no certificate of the own CA yet: cert_get() issues the first one */
    time_t now = time(NULL);
    if (now <= BUILD_EPOCH)
        return false; /* without the time nothing can be decided */
    return exp == 0 /* issued without clock */ || (int64_t)now > exp - (int64_t)RENEW_DAYS * 86400;
}

const char *cert_set(const char *cert, const char *key)
{
    mbedtls_x509_crt c;
    mbedtls_pk_context k;
    rnd r;
    mbedtls_x509_crt_init(&c);
    mbedtls_pk_init(&k);
    const char *err = NULL;
    if (!rnd_init(&r))
        err = "no random source";
    else if (mbedtls_x509_crt_parse(&c, (const unsigned char *)cert, strlen(cert) + 1))
        err = "certificate not readable (PEM expected)";
    else if (mbedtls_pk_parse_key(&k, (const unsigned char *)key, strlen(key) + 1, NULL, 0, rng, &r.drbg))
        err = "key not readable (unencrypted PEM expected)";
    else if (mbedtls_pk_check_pair(&c.pk, &k, rng, &r.drbg))
        err = "key does not belong to the certificate";
    else if (strlen(cert) > 3800 || strlen(key) > 3200)
        err = "certificate chain or key too long";
    else {
        nvs_handle_t h;
        err = "cannot store";
        if (nvs_open("tls", NVS_READWRITE, &h) == ESP_OK) {
            if (put(h, "cert", cert) && put(h, "key", key) && nvs_set_u8(h, "own", 1) == ESP_OK &&
                nvs_commit(h) == ESP_OK)
                err = NULL;
            nvs_erase_key(h, "exp");
            nvs_commit(h);
            nvs_close(h);
        }
    }
    mbedtls_x509_crt_free(&c);
    mbedtls_pk_free(&k);
    rnd_free(&r);
    return err;
}

void cert_clear(void)
{
    nvs_handle_t h;
    if (nvs_open("tls", NVS_READWRITE, &h) == ESP_OK) {
        nvs_erase_key(h, "cert");
        nvs_erase_key(h, "key");
        nvs_erase_key(h, "exp");
        nvs_set_u8(h, "own", 0);
        nvs_commit(h);
        nvs_close(h);
    }
}

size_t cert_info_json(char *buf, size_t max)
{
    char *ca = load_key("ca_crt"), *names = load_key("ca_names"), fp[100] = "";
    if (ca) { /* SHA-256 of the DER certificate, as browsers show it */
        const char *b = strstr(ca, "-----BEGIN CERTIFICATE-----"), *e = strstr(ca, "-----END");
        unsigned char *der = malloc(1500), sha[32];
        size_t dl = 0;
        if (b && e && der) {
            b += 27;
            char *b64 = malloc((size_t)(e - b) + 1);
            size_t o = 0;
            for (const char *p = b; b64 && p < e; p++)
                if (*p != '\r' && *p != '\n')
                    b64[o++] = *p;
            if (b64 && !mbedtls_base64_decode(der, 1500, &dl, (const unsigned char *)b64, o)) {
                mbedtls_sha256(der, dl, sha, 0);
                for (int i = 0; i < 32; i++)
                    snprintf(fp + 3 * i, 4, "%02X%s", sha[i], i < 31 ? ":" : "");
            }
            free(b64);
        }
        free(der);
    }
    nvs_handle_t h;
    int64_t exp = 0;
    if (nvs_open("tls", NVS_READONLY, &h) == ESP_OK) {
        nvs_get_i64(h, "exp", &exp);
        nvs_close(h);
    }
    char now_names[160];
    names_now(now_names, sizeof now_names);
    int n = snprintf(buf, max,
                     "{\"own\":%s,\"ca\":%s,\"names\":\"%s\",\"names_changed\":%s,\"not_after\":%lld,\"ca_sha256\":\"%s\"}",
                     is_own() ? "true" : "false", ca ? "true" : "false", names ? names : now_names,
                     names && strcmp(names, now_names) ? "true" : "false", (long long)exp, fp);
    free(ca);
    free(names);
    return n > 0 && (size_t)n < max ? (size_t)n : 0;
}
