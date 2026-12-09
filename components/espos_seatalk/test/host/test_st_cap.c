/*
 * SPDX-FileCopyrightText: 2026 Marcel Verpaalen
 * SPDX-License-Identifier: Apache-2.0
 */
/* Bus capture (#56): the buffer in both modes, the text format and reading
 * it back, and replaying the captures in captures/ through the link layer
 * and the decoder (a user's capture becomes a regression test: drop the
 * file in captures/ and list it in CMakeLists.txt). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "st_cap.h"
#include "st_codec.h"
#include "st_link.h"
#include "test_util.h"

static const uint8_t DG_10[] = {0x10, 0x01, 0x00, 0x0F};
static const uint8_t DG_84[] = {0x84, 0xC6, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08};

static void test_keep_first_refuses_when_full(void)
{
    uint8_t mem[3 * (ST_CAP_HDR + 4)]; /* room for three 4-byte records */
    st_cap_t c;
    st_cap_init(&c, mem, sizeof mem, false);
    for (uint32_t i = 0; i < 3; i++) {
        CHECK(st_cap_add(&c, ST_CAP_RX, i * 100, DG_10, sizeof DG_10));
    }
    CHECK(!st_cap_add(&c, ST_CAP_RX, 300, DG_10, sizeof DG_10));
    CHECK_EQ_INT(c.records, 3);
    CHECK_EQ_INT(c.dropped, 1);
    CHECK_EQ_INT(c.used, sizeof mem);

    st_cap_iter_t it;
    st_cap_rec_t r;
    st_cap_iter_begin(&c, &it);
    for (uint32_t i = 0; i < 3; i++) {
        CHECK(st_cap_iter_next(&c, &it, &r));
        CHECK_EQ_INT(r.t_ms, i * 100); /* the first three kept */
        CHECK_EQ_INT(r.kind, ST_CAP_RX);
        CHECK_EQ_INT(r.len, sizeof DG_10);
        CHECK_EQ_MEM(r.b, DG_10, sizeof DG_10);
    }
    CHECK(!st_cap_iter_next(&c, &it, &r));
}

static void test_ring_keeps_latest_and_wraps(void)
{
    /* An odd size, so records wrap around the end at different offsets. */
    uint8_t mem[37];
    st_cap_t c;
    st_cap_init(&c, mem, sizeof mem, true);
    for (uint32_t i = 0; i < 50; i++) {
        const uint8_t *d = i % 2 ? DG_84 : DG_10;
        const uint8_t n = i % 2 ? sizeof DG_84 : sizeof DG_10;
        CHECK(st_cap_add(&c, i % 2 ? ST_CAP_TX : ST_CAP_RX, 70000u * i, d, n));
        CHECK(c.used <= c.size);

        /* What must be held, worked out independently: the newest records
         * whose sizes add up to at most the buffer. */
        uint32_t want = 0, bytes = 0;
        for (uint32_t j = i + 1; j-- > 0;) {
            const uint32_t sz = ST_CAP_HDR + (j % 2 ? sizeof DG_84 : sizeof DG_10);
            if (bytes + sz > sizeof mem) {
                break;
            }
            bytes += sz;
            want++;
        }
        CHECK_EQ_INT(c.records, want);
        CHECK_EQ_INT(c.used, bytes);

        /* Everything held is a run of the latest records, newest last. */
        st_cap_iter_t it;
        st_cap_rec_t r;
        st_cap_iter_begin(&c, &it);
        uint32_t k = i + 1 - c.records, seen = 0;
        while (st_cap_iter_next(&c, &it, &r)) {
            CHECK_EQ_INT(r.t_ms, 70000u * k);
            CHECK_EQ_INT(r.len, k % 2 ? sizeof DG_84 : sizeof DG_10);
            CHECK_EQ_MEM(r.b, k % 2 ? DG_84 : DG_10, r.len);
            k++;
            seen++;
        }
        CHECK_EQ_INT(seen, c.records);
        CHECK_EQ_INT(c.records + c.dropped, i + 1);
    }
    CHECK(c.records >= 2);
}

static void test_add_rejects(void)
{
    uint8_t mem[10];
    st_cap_t c;
    st_cap_init(&c, mem, sizeof mem, true);
    CHECK(!st_cap_add(&c, ST_CAP_RX, 0, DG_84, sizeof DG_84)); /* larger than the buffer */
    CHECK(!st_cap_add(&c, (st_cap_kind_t)0, 0, DG_10, sizeof DG_10));
    CHECK(!st_cap_add(&c, ST_CAP_KIND_COUNT, 0, DG_10, sizeof DG_10));
    CHECK(st_cap_add(&c, ST_CAP_MARK, 5, NULL, 0)); /* a marker without a note */
    CHECK_EQ_INT(c.records, 1);
    st_cap_reset(&c);
    CHECK_EQ_INT(c.records, 0);
    CHECK_EQ_INT(c.used, 0);

    st_cap_t none;
    st_cap_init(&none, NULL, 100, false);
    CHECK(!st_cap_add(&none, ST_CAP_RX, 0, DG_10, sizeof DG_10));
}

static void test_position_types(void)
{
    const uint8_t pos[] = {0x50, 0x51, 0x58, 0x82, 0x9E, 0xA1, 0xA2};
    for (size_t i = 0; i < sizeof pos; i++) {
        CHECK(st_cap_is_position(pos[i]));
    }
    CHECK(!st_cap_is_position(0x84));
    CHECK(!st_cap_is_position(0x85)); /* bearing and distance only */
    CHECK(!st_cap_is_position(0x10));
}

static void test_format_and_parse_round_trip(void)
{
    char line[ST_CAP_LINE_MAX];
    st_cap_rec_t r = {.kind = ST_CAP_RX, .len = sizeof DG_84, .t_ms = 0};
    memcpy(r.b, DG_84, sizeof DG_84);
    size_t n = st_cap_format(&r, line, sizeof line);
    CHECK(n > 0 && line[n - 1] == '\n');
    CHECK(strncmp(line, "0         RX     84 C6 07 00 00 00 00 00 08", 43) == 0);
    const st_dgram_info_t *info = st_codec_info(0x84);
    CHECK(info && strstr(line, info->name) != NULL);

    st_cap_rec_t back;
    CHECK(st_cap_parse(line, &back));
    CHECK_EQ_INT(back.kind, ST_CAP_RX);
    CHECK_EQ_INT(back.t_ms, 0);
    CHECK_EQ_INT(back.len, sizeof DG_84);
    CHECK_EQ_MEM(back.b, DG_84, sizeof DG_84);

    /* Every kind, including a long datagram and a type the codec does not know. */
    const uint8_t kinds[] = {ST_CAP_RX, ST_CAP_TX, ST_CAP_COL, ST_CAP_NOECHO, ST_CAP_FLAG, ST_CAP_INC};
    for (size_t k = 0; k < sizeof kinds; k++) {
        st_cap_rec_t a = {.kind = kinds[k], .len = 18, .t_ms = 4000000000u};
        for (uint8_t i = 0; i < a.len; i++) {
            a.b[i] = (uint8_t)(0xF7 + i * 13);
        }
        n = st_cap_format(&a, line, sizeof line);
        CHECK(n > 0);
        CHECK(strstr(line, "  ") != NULL);
        CHECK(st_cap_parse(line, &back));
        CHECK_EQ_INT(back.kind, a.kind);
        CHECK_EQ_INT(back.t_ms, a.t_ms);
        CHECK_EQ_INT(back.len, a.len);
        CHECK_EQ_MEM(back.b, a.b, a.len);
    }
    CHECK(strstr(line, "incomplete") != NULL);

    /* A marker: the note as text, kept on one line. */
    st_cap_rec_t m = {.kind = ST_CAP_MARK, .t_ms = 2210};
    const char note[] = "pressed +10\non the ST2000";
    m.len = (uint8_t)strlen(note);
    memcpy(m.b, note, m.len);
    n = st_cap_format(&m, line, sizeof line);
    CHECK_EQ_INT(strcmp(line, "2210      MARK   pressed +10?on the ST2000\n"), 0);
    CHECK(st_cap_parse(line, &back));
    CHECK_EQ_INT(back.kind, ST_CAP_MARK);
    CHECK_EQ_INT(back.len, m.len);
    CHECK_EQ_MEM(back.b, "pressed +10?on the ST2000", m.len);

    /* The note holds the decoded values, in instrument units. */
    st_cap_rec_t w = {.kind = ST_CAP_RX, .len = sizeof DG_10, .t_ms = 112};
    memcpy(w.b, DG_10, sizeof DG_10);
    CHECK(st_cap_format(&w, line, sizeof line) > 0);
    CHECK(strstr(line, "  wind_angle: wind_angle_apparent=7.5 deg\n") != NULL);
    const uint8_t dg_lamp[] = {0x30, 0x70, 0x0C};
    w.len = sizeof dg_lamp;
    w.kind = ST_CAP_TX;
    memcpy(w.b, dg_lamp, sizeof dg_lamp);
    CHECK(st_cap_format(&w, line, sizeof line) > 0);
    CHECK(strstr(line, "lamp: lamp_level=3\n") != NULL);
    const uint8_t dg_bad[] = {0x10, 0x02, 0x00, 0x0F, 0x00}; /* a known type, wrong length */
    w.len = sizeof dg_bad;
    memcpy(w.b, dg_bad, sizeof dg_bad);
    CHECK(st_cap_format(&w, line, sizeof line) > 0);
    CHECK(strstr(line, "wind_angle: bad length\n") != NULL);
    /* The longest line fits ST_CAP_LINE_MAX. */
    st_cap_rec_t big = {.kind = ST_CAP_RX, .len = ST_CAP_MAX_BYTES, .t_ms = UINT32_MAX};
    memset(big.b, 0xFF, sizeof big.b);
    big.b[0] = 0x84;
    CHECK(st_cap_format(&big, line, sizeof line) > 0);

    /* Too small a buffer: nothing written. */
    CHECK_EQ_INT(st_cap_format(&r, line, 10), 0);
    CHECK_EQ_INT(line[0], '\0');

    /* Not record lines. */
    CHECK(!st_cap_parse("# ms dir bytes note", &back));
    CHECK(!st_cap_parse("", &back));
    CHECK(!st_cap_parse("12 XX 10 01 00 0F", &back));
    CHECK(!st_cap_parse("12 RX", &back));
    CHECK(!st_cap_parse("12 RX 10 01 00 0F GG", &back)); /* a bad byte, not a note */
    CHECK(st_cap_parse("12 RX 10 01 00 0F \n", &back) && back.len == 4); /* a trailing space */
    CHECK(!st_cap_parse(st_cap_columns(), &back));
}

/* Replay one capture file: every RX line goes through the link layer as
 * the PHY would deliver it and must come out as the same datagram, then
 * through the decoder. Returns the number of RX lines replayed. */
static int replay(const char *path)
{
    FILE *f = fopen(path, "r");
    CHECK(f != NULL);
    if (!f) {
        return 0;
    }
    st_link_t l;
    st_link_init(&l);
    char line[1024];
    int rx = 0, decoded = 0, lines = 0;
    while (fgets(line, sizeof line, f)) {
        if (!strchr(line, '\n') && !feof(f)) {
            /* Longer than the buffer: only the header's settings lines are; skip the rest. */
            CHECK(line[0] == '#');
            int ch;
            while ((ch = fgetc(f)) != EOF && ch != '\n') {
            }
            continue;
        }
        st_cap_rec_t r;
        if (!st_cap_parse(line, &r)) {
            CHECK(line[0] == '#' || line[0] == '\n'); /* only comments and record lines in a capture */
            continue;
        }
        lines++;
        if (r.kind != ST_CAP_RX) {
            continue;
        }
        rx++;
        st_datagram_t dg;
        st_link_event_t ev = ST_LINK_NONE;
        /* The PHY's timestamps are the low 32 bits of a microsecond clock and
         * wrap every 71.6 minutes; st_link works with differences, so a long
         * capture wraps here the way it did on the bus. */
        uint32_t t = r.t_ms * 1000u + 50000u; /* a quiet gap before each datagram */
        for (uint8_t i = 0; i < r.len; i++) {
            const st_rx_char_t ch = {.t_us = t, .data = r.b[i], .flags = i == 0 ? ST_F_CMD : 0};
            t += ST_CHAR_US;
            ev = st_link_feed(&l, &ch, &dg);
            if (i + 1 < r.len) {
                CHECK_EQ_INT(ev, ST_LINK_NONE);
            }
        }
        CHECK_EQ_INT(ev, ST_LINK_DATAGRAM);
        if (ev == ST_LINK_DATAGRAM) {
            CHECK_EQ_INT(dg.len, r.len);
            CHECK_EQ_MEM(dg.b, r.b, r.len);
            st_decoded_t dec;
            const st_dec_status_t ds = st_codec_decode(dg.b, dg.len, &dec);
            const st_dgram_info_t *info = st_codec_info(dg.b[0]);
            if (info && info->can_decode) {
                /* A type we decode must still decode; one with a length the type
                 * cannot have (a real bus can send it) must be refused, not crash. */
                CHECK(ds == ST_DEC_OK || (ds == ST_DEC_BAD_LENGTH && (info->len == 0 || dg.len != info->len)));
                decoded += ds == ST_DEC_OK;
            }
        }
    }
    CHECK(!ferror(f)); /* a read error is not the end of the file */
    fclose(f);
    printf("    %s: %d lines, %d RX, %d decoded\n", path, lines, rx, decoded);
    CHECK(lines > 0);
    return rx;
}

static void test_replay_captures(void)
{
    static const char *const files[] = {ST_CAP_CAPTURES};
    for (size_t i = 0; i < sizeof files / sizeof files[0]; i++) {
        CHECK(replay(files[i]) > 0);
    }
}

int main(void)
{
    RUN(test_keep_first_refuses_when_full);
    RUN(test_ring_keeps_latest_and_wraps);
    RUN(test_add_rejects);
    RUN(test_position_types);
    RUN(test_format_and_parse_round_trip);
    RUN(test_replay_captures);
    return test_report();
}
