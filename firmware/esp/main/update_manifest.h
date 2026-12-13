/*
 * Release manifest (platform independent, host tests in ../test).
 *
 * p300-manifest.txt (signed: p300-manifest.sig = ECDSA P-256 / SHA-256 over the file, DER):
 *   p300-update 1
 *   version v3.0.1
 *   file xiao p300-esp-xiao.bin 1510000 <sha256 hex>
 * One "file" line per image; the XIAO firmware is one image for both modes ("xiao"), with the AVR firmware embedded.
 * The file name must stay the same over the releases: an older version is fetched again by tag and this name.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MANIFEST_FILES 4
#define BUNDLE_MAX_MANIFEST 2048 /* largest manifest / signature fetched */
#define BUNDLE_MAX_SIG 160

typedef struct {
    char mode[16];
    char file[64];
    uint32_t size;
    uint8_t sha256[32];
} manifest_file;

typedef struct {
    char version[32];
    manifest_file files[MANIFEST_FILES];
    int n_files;
} update_manifest;

bool manifest_parse(const char *text, size_t len, update_manifest *m);
const manifest_file *manifest_find(const update_manifest *m, const char *mode);

/* Versions "vX.Y.Z" with an optional git describe suffix "-N-gHASH[-dirty]" (N commits after the tag).
 * Returns >0 if a is newer than b, <0 if older, 0 if equal or not comparable. */
int version_cmp(const char *a, const char *b);
