#include "update_manifest.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "json_util.h"

static bool word(const char **p, const char *end, char *out, size_t max)
{
    while (*p < end && (**p == ' ' || **p == '\t'))
        (*p)++;
    size_t n = 0;
    while (*p < end && **p != ' ' && **p != '\t' && **p != '\n' && **p != '\r') {
        if (n + 1 >= max)
            return false;
        out[n++] = *(*p)++;
    }
    out[n] = 0;
    return n > 0;
}

bool manifest_parse(const char *text, size_t len, update_manifest *m)
{
    memset(m, 0, sizeof *m);
    const char *p = text, *end = text + len;
    bool header = false;
    while (p < end) {
        const char *eol = memchr(p, '\n', (size_t)(end - p));
        const char *le = eol ? eol : end;
        char k[16], a[64];
        const char *q = p;
        if (word(&q, le, k, sizeof k)) {
            if (!strcmp(k, "p300-update")) {
                if (!word(&q, le, a, sizeof a) || strcmp(a, "1"))
                    return false; /* other format version */
                header = true;
            } else if (!strcmp(k, "version")) {
                if (!word(&q, le, m->version, sizeof m->version))
                    return false;
            } else if (!strcmp(k, "file")) {
                if (m->n_files >= MANIFEST_FILES)
                    return false;
                manifest_file *f = &m->files[m->n_files];
                char size[16], sha[72];
                if (!word(&q, le, f->mode, sizeof f->mode) || !word(&q, le, f->file, sizeof f->file) ||
                    !word(&q, le, size, sizeof size) || !word(&q, le, sha, sizeof sha) ||
                    hex_parse(sha, f->sha256, sizeof f->sha256) != 32)
                    return false;
                char *e;
                unsigned long s = strtoul(size, &e, 10);
                if (*e || !s || s > 0x1000000ul)
                    return false;
                f->size = (uint32_t)s;
                if (strchr(f->file, '/'))
                    return false; /* file names only, the URL is built by the updater */
                m->n_files++;
            } /* unknown keys: ignored (forward compatible) */
        }
        p = eol ? eol + 1 : end;
    }
    return header && m->version[0] && m->n_files > 0;
}

const manifest_file *manifest_find(const update_manifest *m, const char *mode)
{
    for (int i = 0; i < m->n_files; i++)
        if (!strcmp(m->files[i].mode, mode))
            return &m->files[i];
    return NULL;
}

static bool vparse(const char *s, long v[4])
{
    if (*s == 'v' || *s == 'V')
        s++;
    char *e;
    for (int i = 0; i < 3; i++) {
        v[i] = strtol(s, &e, 10);
        if (e == s || v[i] < 0)
            return false;
        s = e;
        if (i < 2) {
            if (*s != '.')
                return false;
            s++;
        }
    }
    v[3] = 0;
    if (*s == '-') { /* git describe: -N-gHASH; other suffixes (e.g. -rc1) count as 0 */
        long n = strtol(s + 1, &e, 10);
        if (e != s + 1 && !strncmp(e, "-g", 2))
            v[3] = n;
    }
    return true;
}

int version_cmp(const char *a, const char *b)
{
    long x[4], y[4];
    if (!vparse(a, x) || !vparse(b, y))
        return 0;
    for (int i = 0; i < 4; i++)
        if (x[i] != y[i])
            return x[i] > y[i] ? 1 : -1;
    return 0;
}

