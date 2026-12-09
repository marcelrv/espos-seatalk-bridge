/*
 * SPDX-FileCopyrightText: 2026 Marcel Verpaalen
 * SPDX-License-Identifier: Apache-2.0
 *
 * Bus capture buffer (#56): a recording of SeaTalk traffic in RAM, for a
 * bug report.
 *
 * Pure C, no hardware, no allocation: the caller hands it the memory. A
 * record is stored as kind (1 byte), length (1), time in ms since the start
 * of the recording (4, little endian), then the bytes: about 12 bytes for a
 * typical datagram. Adding only copies bytes, so it is cheap enough for the
 * bus task; text is made only when the recording is read (st_cap_format()).
 *
 * Two ways to handle a full buffer:
 *  - keep first (ring = false): st_cap_add() refuses what does not fit;
 *  - keep latest (ring = true): the oldest whole records are dropped.
 *
 * The text format, one line per record, is what the download holds and what
 * st_cap_parse() reads back (the host test replays captures with it):
 *   <ms>  <KIND>  <hex bytes>  <note>
 * MARK lines hold a note instead of bytes.
 *
 * Not thread safe: the caller serialises access.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ST_CAP_RX = 1,  /* a valid datagram from another device */
    ST_CAP_TX,      /* a datagram the bridge sent (echoed correctly) */
    ST_CAP_COL,     /* a send that collided: the bytes up to the differing one */
    ST_CAP_NOECHO,  /* a send whose echo did not come back */
    ST_CAP_FLAG,    /* received complete, but with a doubtful byte */
    ST_CAP_INC,     /* received cut off: the bytes that arrived */
    ST_CAP_MARK,    /* a marker from the user; the bytes are its note */
    ST_CAP_KIND_COUNT
} st_cap_kind_t;

#define ST_CAP_HDR 6u          /* kind, len, 4 bytes ms */
#define ST_CAP_MAX_BYTES 255u  /* most bytes in one record */
#define ST_CAP_NOTE_MAX 64u    /* longest marker note */

typedef struct {
    uint8_t *mem;
    uint32_t size;
    uint32_t head;    /* offset of the oldest record */
    uint32_t used;    /* bytes in use */
    uint32_t records; /* records held */
    uint32_t dropped; /* ring: oldest records dropped; keep first: records refused */
    bool ring;
} st_cap_t;

typedef struct {
    uint8_t kind; /* st_cap_kind_t */
    uint8_t len;
    uint32_t t_ms;
    uint8_t b[ST_CAP_MAX_BYTES];
} st_cap_rec_t;

typedef struct {
    uint32_t off;  /* offset of the next record */
    uint32_t left; /* records still to read */
} st_cap_iter_t;

/* Use mem[0..size) for records; empties the buffer. */
void st_cap_init(st_cap_t *c, void *mem, uint32_t size, bool ring);
/* Empty the buffer, keep the memory and the mode. */
void st_cap_reset(st_cap_t *c);

/* Add one record. False when it is not stored: keep first and it does not
 * fit (counted in dropped), a record larger than the whole buffer, or a bad
 * kind. In a ring the oldest records make room. */
bool st_cap_add(st_cap_t *c, st_cap_kind_t kind, uint32_t t_ms, const uint8_t *b, uint8_t len);

/* Read the records, oldest first. The buffer must not change while reading. */
void st_cap_iter_begin(const st_cap_t *c, st_cap_iter_t *it);
bool st_cap_iter_next(const st_cap_t *c, st_cap_iter_t *it, st_cap_rec_t *out);

/* "RX", "TX", "COL", "NOECHO", "FLAG", "INC", "MARK"; "?" otherwise. */
const char *st_cap_kind_name(uint8_t kind);

/* True for the datagram types that hold a position or a waypoint's name or
 * position (50, 51, 58, 82, 9E, A1, A2): the "leave out position" option. */
bool st_cap_is_position(uint8_t cmd);

/* One record as one text line with '\n', NUL terminated. Returns its length,
 * or 0 when it does not fit in n (ST_CAP_LINE_MAX always fits). The note
 * column of RX and TX lines holds the type's name and the values the codec
 * decodes from it, in the units an instrument shows (deg, kn, nm, m, C):
 * "wind_angle: wind_angle_apparent=15.0 deg"; other lines say what
 * happened ("collision", "incomplete (cut off)"). Made only when the
 * recording is read, never on the bus task. */
#define ST_CAP_LINE_MAX 1400u
size_t st_cap_format(const st_cap_rec_t *r, char *buf, size_t n);

/* The column titles, as a comment line for the file header. */
const char *st_cap_columns(void);

/* Parse one line back into a record. False for a comment ('#'), an empty
 * line or one that is not a record line. */
bool st_cap_parse(const char *line, st_cap_rec_t *out);

#ifdef __cplusplus
}
#endif
