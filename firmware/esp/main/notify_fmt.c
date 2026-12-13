#include "notify_fmt.h"

#include <stdio.h>
#include <string.h>

size_t url_encode(char *out, size_t max, const char *s)
{
    static const char hx[] = "0123456789ABCDEF";
    size_t o = 0;
    for (; *s; s++) {
        unsigned char c = (unsigned char)*s;
        bool keep = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || strchr("-_.~", c);
        if (o + (keep ? 1 : 3) >= max)
            return 0;
        if (keep) {
            out[o++] = (char)c;
        } else {
            out[o++] = '%';
            out[o++] = hx[c >> 4];
            out[o++] = hx[c & 15];
        }
    }
    out[o] = 0;
    return o;
}

size_t base64_encode(char *out, size_t max, const uint8_t *in, size_t n)
{
    static const char a[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    size_t need = (n + 2) / 3 * 4;
    if (need + 1 > max)
        return 0;
    size_t o = 0;
    for (size_t i = 0; i < n; i += 3) {
        uint32_t v = (uint32_t)in[i] << 16 | (i + 1 < n ? (uint32_t)in[i + 1] << 8 : 0) | (i + 2 < n ? in[i + 2] : 0);
        out[o++] = a[(v >> 18) & 63];
        out[o++] = a[(v >> 12) & 63];
        out[o++] = i + 1 < n ? a[(v >> 6) & 63] : '=';
        out[o++] = i + 2 < n ? a[v & 63] : '=';
    }
    out[o] = 0;
    return o;
}

size_t issue_link(char *out, size_t max, const char *repo, const char *title, const char *body)
{
    int n = snprintf(out, max, "https://github.com/%s/issues/new?title=", repo);
    if (n < 0 || (size_t)n >= max)
        return 0;
    size_t o = (size_t)n, k;
    if (!(k = url_encode(out + o, max - o, title)))
        return 0;
    o += k;
    if (o + 6 >= max)
        return 0;
    memcpy(out + o, "&body=", 7);
    o += 6;
    if (!(k = url_encode(out + o, max - o, body)))
        return 0;
    return o + k;
}

size_t header_word(char *out, size_t max, const char *s)
{
    bool ascii = true;
    for (const char *p = s; *p; p++)
        ascii &= (unsigned char)*p < 0x80;
    size_t n = strlen(s);
    if (ascii) {
        if (n + 1 > max)
            return 0;
        memcpy(out, s, n + 1);
        return n;
    }
    if (max < 13)
        return 0;
    memcpy(out, "=?UTF-8?B?", 10);
    size_t k = base64_encode(out + 10, max - 12, (const uint8_t *)s, n);
    if (!k)
        return 0;
    memcpy(out + 10 + k, "?=", 3);
    return 12 + k;
}

size_t mail_message(char *out, size_t max, const char *from, const char *to, const char *subject, const char *date,
                    const char *body)
{
    char subj[320];
    if (!header_word(subj, sizeof subj, subject))
        return 0;
    int n = snprintf(out, max,
                     "From: %s\r\nTo: %s\r\nSubject: %s\r\n%s%s%sMIME-Version: 1.0\r\n"
                     "Content-Type: text/plain; charset=UTF-8\r\nContent-Transfer-Encoding: 8bit\r\n\r\n",
                     from, to, subj, date ? "Date: " : "", date ? date : "", date ? "\r\n" : "");
    if (n < 0 || (size_t)n >= max)
        return 0;
    size_t o = (size_t)n;
    bool line_start = true;
    for (const char *p = body; *p; p++) {
        if (o + 3 >= max)
            return 0;
        if (line_start && *p == '.')
            out[o++] = '.'; /* dot-stuffing (RFC 5321 4.5.2) */
        if (*p == '\n') {
            if (o == 0 || out[o - 1] != '\r')
                out[o++] = '\r';
            out[o++] = '\n';
            line_start = true;
        } else {
            out[o++] = *p;
            line_start = false;
        }
    }
    if (o + 3 >= max)
        return 0;
    if (!line_start) {
        out[o++] = '\r';
        out[o++] = '\n';
    }
    out[o] = 0;
    return o;
}
