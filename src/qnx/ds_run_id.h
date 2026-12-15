#ifndef DS_RUN_ID_H
#define DS_RUN_ID_H

#include <stddef.h>
#include <string.h>

#define DS_RUN_ID_CAPACITY 33U
#define DS_RUN_ID_MAX_LENGTH 32U
#define DS_RUN_ID_DEFAULT "unlabeled"

/* Match the dashboard contract exactly: ASCII letters, digits, '.', '_' and '-'. */
static inline int ds_run_id_is_valid(const char *value)
{
    size_t i, length;
    if (value == NULL) return 0;
    length = strlen(value);
    if (length == 0U || length > DS_RUN_ID_MAX_LENGTH) return 0;
    for (i = 0; i < length; ++i) {
        const unsigned char c = (unsigned char)value[i];
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
              (c >= '0' && c <= '9') || c == '.' || c == '_' || c == '-'))
            return 0;
    }
    return 1;
}

/* Always leaves a valid ID in dst. Returns 1 for source, 0 for empty/default,
 * and -1 when source was rejected and the default was selected. */
static inline int ds_run_id_load(char dst[DS_RUN_ID_CAPACITY], const char *source)
{
    memcpy(dst, DS_RUN_ID_DEFAULT, sizeof(DS_RUN_ID_DEFAULT));
    if (source == NULL || source[0] == '\0') return 0;
    if (!ds_run_id_is_valid(source)) return -1;
    memcpy(dst, source, strlen(source) + 1U);
    return 1;
}

/* Produce a single-line, bounded, escaped representation for diagnostics. */
static inline void ds_run_id_escape(const char *source, char *dst, size_t capacity)
{
    static const char hex[] = "0123456789ABCDEF";
    size_t i, used = 0U;
    if (capacity == 0U) return;
    if (source == NULL) source = "(null)";
    for (i = 0U; source[i] != '\0' && i < DS_RUN_ID_MAX_LENGTH; ++i) {
        const unsigned char c = (unsigned char)source[i];
        if (c == '\\' || c == '"') {
            if (used + 2U >= capacity) break;
            dst[used++] = '\\';
            dst[used++] = (char)c;
        } else if (c < 0x20U || c >= 0x7fU) {
            if (used + 4U >= capacity) break;
            dst[used++] = '\\';
            dst[used++] = 'x';
            dst[used++] = hex[c >> 4];
            dst[used++] = hex[c & 0x0fU];
        } else {
            if (used + 1U >= capacity) break;
            dst[used++] = (char)c;
        }
    }
    if (source[i] != '\0' && used + 3U < capacity) {
        dst[used++] = '.';
        dst[used++] = '.';
        dst[used++] = '.';
    }
    dst[used] = '\0';
}

#endif