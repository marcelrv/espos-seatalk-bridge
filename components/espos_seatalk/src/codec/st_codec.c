/*
 * SPDX-FileCopyrightText: 2026 Marcel Verpaalen
 * SPDX-License-Identifier: Apache-2.0
 */
/* SeaTalk 1 codec: see include/st_codec.h for the contract and sources. */
#include "st_codec.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define ST_PI 3.14159265358979323846
#define ST_FT_M 0.3048
#define ST_KN_MS (1852.0 / 3600.0)
#define ST_NM_M 1852.0
#define ST_MPH_MS 0.44704
#define ST_K_OFFSET 273.15

#define ODD_53 0x8
#define ODD_89 0x8 /* Knauf: (U & 0xC) / 8; not the emulator's 0x4 (see header) */
#define ODD_9C 0x4

static const st_dgram_info_t k_table[] = {
    {0x00, 5, "depth", true, true, {ST_Q_DEPTH_BELOW_TRANSDUCER, ST_Q_NONE}, 1000},
    {0x10, 4, "wind_angle", true, true, {ST_Q_WIND_ANGLE_APPARENT, ST_Q_NONE}, 500},
    {0x11, 4, "wind_speed", true, true, {ST_Q_WIND_SPEED_APPARENT, ST_Q_NONE}, 500},
    {0x20, 4, "stw", true, true, {ST_Q_SPEED_THROUGH_WATER, ST_Q_NONE}, 1000},
    {0x21, 5, "trip", true, true, {ST_Q_TRIP_LOG, ST_Q_NONE}, 5000},
    {0x22, 5, "total_log", true, true, {ST_Q_TOTAL_LOG, ST_Q_NONE}, 5000},
    {0x23, 4, "water_temp_int", true, true, {ST_Q_WATER_TEMPERATURE, ST_Q_NONE}, 5000},
    {0x25, 7, "log", true, true, {ST_Q_TOTAL_LOG, ST_Q_TRIP_LOG}, 5000},
    {0x26, 7, "stw_precise", true, true, {ST_Q_SPEED_THROUGH_WATER, ST_Q_NONE}, 2000},
    {0x27, 4, "water_temp", true, true, {ST_Q_WATER_TEMPERATURE, ST_Q_NONE}, 5000},
    {0x30, 3, "lamp", true, false, {ST_Q_LAMP_LEVEL, ST_Q_NONE}, 0},
    {0x52, 4, "sog", true, true, {ST_Q_SPEED_OVER_GROUND, ST_Q_NONE}, 1000},
    {0x53, 3, "cog", true, true, {ST_Q_COURSE_OVER_GROUND_MAGNETIC, ST_Q_NONE}, 1000},
    {0x36, 3, "mob_cancel", true, false, {ST_Q_NONE}, 0},  /* flag only: ST_DF_MOB_CANCEL */
    {0x66, 3, "wind_alarm", true, false, {ST_Q_WIND_ALARM, ST_Q_NONE}, 0},
    {0x68, 4, "alarm_ack", true, false, {ST_Q_ALARM_ACK, ST_Q_NONE}, 0},
    {0x6E, 10, "mob", true, false, {ST_Q_NONE}, 0},        /* flag only: ST_DF_MOB */
    {0x50, 5, "latitude", true, true, {ST_Q_LATITUDE, ST_Q_NONE}, 1000},
    {0x51, 5, "longitude", true, true, {ST_Q_LONGITUDE, ST_Q_NONE}, 1000},
    {0x54, 4, "gps_time", true, true, {ST_Q_TIME, ST_Q_NONE}, 1000},
    {0x56, 4, "gps_date", true, true, {ST_Q_DATE, ST_Q_NONE}, 5000},
    {0x57, 3, "gps_info", true, false, {ST_Q_SATELLITES, ST_Q_HDOP_RAW}, 0},
    {0x58, 8, "position_raw", true, false, {ST_Q_LATITUDE_RAW, ST_Q_LONGITUDE_RAW}, 0},
    {0x82, 8, "waypoint_name", true, true, {ST_Q_WAYPOINT_NAME, ST_Q_NONE}, 5000},
    {0x83, 0, "course_computer", true, false, {ST_Q_PILOT_FAILURE, ST_Q_NONE}, 0}, /* 10 or 11 bytes, see decode */
    {0x84, 9, "autopilot_status", true, false,
     {ST_Q_HEADING_MAGNETIC, ST_Q_AUTOPILOT_TARGET_HEADING_MAGNETIC, ST_Q_RUDDER_ANGLE, ST_Q_AUTOPILOT_STATE}, 0},
    {0x85, 9, "waypoint_nav", true, true,
     {ST_Q_CROSS_TRACK_ERROR, ST_Q_WAYPOINT_BEARING_TRUE, ST_Q_WAYPOINT_BEARING_MAGNETIC, ST_Q_WAYPOINT_DISTANCE}, 1000},
    {0x89, 5, "compass", true, true, {ST_Q_HEADING_MAGNETIC, ST_Q_NONE}, 1000}, /* ST50 reads heading from 89 (measured) */
    {0x95, 9, "autopilot_setting", true, false,
     {ST_Q_HEADING_MAGNETIC, ST_Q_AUTOPILOT_TARGET_HEADING_MAGNETIC, ST_Q_RUDDER_ANGLE, ST_Q_AUTOPILOT_STATE}, 0},
    {0x99, 3, "variation", true, true, {ST_Q_MAGNETIC_VARIATION, ST_Q_NONE}, 5000},
    {0x9C, 4, "heading_rudder", true, true, {ST_Q_HEADING_MAGNETIC, ST_Q_RUDDER_ANGLE}, 1000}, /* autopilot style; ST50 ignores it */
    {0x9E, 0, "waypoint_def", true, false, /* 15 or 16 bytes, see decode */
     {ST_Q_WAYPOINT_DEF_ID, ST_Q_WAYPOINT_DEF_LATITUDE, ST_Q_WAYPOINT_DEF_LONGITUDE}, 0},
    {0xA5, 0, "gps_fix", true, false, {ST_Q_SATELLITES, ST_Q_GNSS_QUALITY, ST_Q_HDOP_RAW}, 0}, /* length varies, see decode */
    {0xA1, 16, "destination", true, false, {ST_Q_DEST_NAME_PART, ST_Q_DEST_NAME_RECORD, ST_Q_DEST_NAME_KEY}, 0},
    {0xA2, 7, "arrival", true, false, {ST_Q_ARRIVAL_WAYPOINT, ST_Q_NONE}, 0},
};

#define TABLE_N (sizeof(k_table) / sizeof(k_table[0]))
_Static_assert(TABLE_N <= ST_CODEC_MAX_TYPES, "raise ST_CODEC_MAX_TYPES: every type needs a scheduler slot");

const st_dgram_info_t *st_codec_info(uint8_t cmd)
{
    for (size_t i = 0; i < TABLE_N; i++) {
        if (k_table[i].cmd == cmd) return &k_table[i];
    }
    return NULL;
}

const st_dgram_info_t *st_codec_table(uint8_t *count)
{
    if (count) *count = (uint8_t)TABLE_N;
    return k_table;
}

const char *st_quantity_name(st_quantity_t q)
{
    static const char *const names[ST_Q_COUNT] = {
        "none",
        "depth_below_transducer",
        "wind_angle_apparent",
        "wind_speed_apparent",
        "speed_through_water",
        "trip_log",
        "total_log",
        "water_temperature",
        "speed_over_ground",
        "course_over_ground_magnetic",
        "heading_magnetic",
        "rudder_angle",
        "lamp_level",
        "autopilot_target_heading_magnetic",
        "autopilot_state",
        "magnetic_variation",
        "cross_track_error",
        "waypoint_bearing_true",
        "waypoint_bearing_magnetic",
        "waypoint_distance",
        "waypoint_name",
        "latitude",
        "longitude",
        "latitude_raw",
        "longitude_raw",
        "time",
        "date",
        "satellites",
        "hdop_raw",
        "gnss_quality",
        "dest_name_part",
        "dest_name_record",
        "dest_name_key",
        "arrival_waypoint",
        "wind_alarm",
        "alarm_ack",
        "waypoint_def_id",
        "waypoint_def_latitude",
        "waypoint_def_longitude",
        "pilot_failure",
    };
    if ((int)q < 0 || (int)q >= (int)ST_Q_COUNT) return "?";
    return names[q];
}

/* ---------------------------------------------------------------- decode */

static void add(st_decoded_t *o, st_quantity_t q, double v)
{
    if (o->n >= ST_DEC_MAX_VALUES) return;
    o->v[o->n].q = q;
    o->v[o->n].kind = ST_V_NUMBER;
    o->v[o->n].value = v;
    o->n++;
}

static void add_code(st_decoded_t *o, st_quantity_t q, int32_t code)
{
    if (o->n >= ST_DEC_MAX_VALUES) return;
    o->v[o->n].q = q;
    o->v[o->n].kind = ST_V_CODE;
    o->v[o->n].code = code;
    o->n++;
}

/* Text of n characters (at most ST_TEXT_MAX), always NUL-terminated. */
static void add_text(st_decoded_t *o, st_quantity_t q, const char *s, size_t n)
{
    if (o->n >= ST_DEC_MAX_VALUES) return;
    if (n > ST_TEXT_MAX) n = ST_TEXT_MAX;
    o->v[o->n].q = q;
    o->v[o->n].kind = ST_V_TEXT;
    memcpy(o->v[o->n].text, s, n);
    o->v[o->n].text[n] = '\0';
    o->n++;
}

static void add_time(st_decoded_t *o, unsigned h, unsigned m, unsigned s)
{
    if (o->n >= ST_DEC_MAX_VALUES) return;
    o->v[o->n].q = ST_Q_TIME;
    o->v[o->n].kind = ST_V_TIME;
    o->v[o->n].time.hour = (uint8_t)h;
    o->v[o->n].time.min = (uint8_t)m;
    o->v[o->n].time.sec = (uint8_t)s;
    o->n++;
}

static void add_date(st_decoded_t *o, unsigned year, unsigned month, unsigned day)
{
    if (o->n >= ST_DEC_MAX_VALUES) return;
    o->v[o->n].q = ST_Q_DATE;
    o->v[o->n].kind = ST_V_DATE;
    o->v[o->n].date.year = (uint16_t)year;
    o->v[o->n].date.month = (uint8_t)month;
    o->v[o->n].date.day = (uint8_t)day;
    o->n++;
}

static unsigned le16(const uint8_t *b) { return (unsigned)b[0] | ((unsigned)b[1] << 8); }

static double deg_to_rad(double deg) { return deg * ST_PI / 180.0; }

/* Heading/course in whole degrees, kept modulo 360, as radians 0..2pi. */
static double heading_rad(int deg)
{
    deg %= 360;
    if (deg < 0) deg += 360;
    return deg_to_rad((double)deg);
}

/* 53 / 89 share this layout (Knauf). */
static int heading_deg_53(const uint8_t *b)
{
    int u = b[1] >> 4;
    int vw = b[2];
    return (u & 0x3) * 90 + (vw & 0x3F) * 2 + (u & 0xC) / 8;
}

/* Heading of 9C, 84 and 95 (U = high nibble of byte 1, VW = byte 2): the low
 * 6 bits of VW are the half-quadrant, U & 3 the quadrant, U & 0xC the odd
 * degree. Sets the turning-right flag (U & 8). */
static int heading_deg_9c(const uint8_t *b, st_decoded_t *out)
{
    int u = b[1] >> 4, vw = b[2];
    int odd = (u & 0xC) ? (((u & 0xC) == 0xC) ? 2 : 1) : 0;
    if (u & 8) out->flags |= ST_DF_TURNING_RIGHT;
    return (u & 0x3) * 90 + (vw & 0x3F) * 2 + odd;
}

/* 84 and 95 share heading, target, rudder and mode (Knauf). Target: V = high
 * nibble of byte 2 (bits 6-7 of it are the quadrant), XY = byte 3, in half
 * degrees. Mode from Z = low nibble of byte 4. */
static void decode_autopilot(const uint8_t *b, st_decoded_t *out)
{
    int v = b[2] >> 4, z = b[4] & 0x0F;
    double target = (double)(((v & 0xC) >> 2) * 90) + (double)b[3] / 2.0;
    int32_t state = ST_AP_STANDBY;
    if (z & 2) state = ST_AP_AUTO;
    if (z & 4) state = ST_AP_WIND;
    if (z & 8) state = ST_AP_ROUTE;
    add(out, ST_Q_HEADING_MAGNETIC, heading_rad(heading_deg_9c(b, out)));
    if (target < 360.0) add(out, ST_Q_AUTOPILOT_TARGET_HEADING_MAGNETIC, deg_to_rad(target)); /* else not a heading */
    add(out, ST_Q_RUDDER_ANGLE, deg_to_rad((double)(int8_t)b[6]));
    add_code(out, ST_Q_AUTOPILOT_STATE, state);
}

/* 85 (Knauf, SignalK): 85 X6 XX VU ZW ZZ YF 00 yf. F says which of cross-track
 * error (F&1), bearing (F&2) and distance (F&4) are present; yf must be the
 * complement of YF. Not verified against a bus capture. */
static void decode_waypoint_nav(const uint8_t *b, st_decoded_t *out)
{
    const unsigned x = b[1] >> 4, xx = b[2];
    const unsigned v = b[3] >> 4, u = b[3] & 0x0F;
    const unsigned z = b[4] >> 4, w = b[4] & 0x0F, zz = b[5];
    const unsigned y = b[6] >> 4, f = b[6] & 0x0F;

    if (b[8] != (uint8_t)(0xFF - b[6])) {
        out->flags |= ST_DF_INVALID;
        return;
    }
    if (f & 1) {
        const unsigned raw = (xx << 4) | x;
        /* +0.0 for zero, never -0.0 */
        const double xte = (double)raw / 100.0 * ST_NM_M;
        add(out, ST_Q_CROSS_TRACK_ERROR, ((y & 4) && raw) ? -xte : xte);
    }
    if (f & 2) {
        const double deg = (double)((u & 3) * 90) + (double)((w << 4) | v) / 2.0;
        if (deg < 360.0) add(out, (u & 8) ? ST_Q_WAYPOINT_BEARING_TRUE : ST_Q_WAYPOINT_BEARING_MAGNETIC, deg_to_rad(deg));
    }
    if (f & 4) {
        const double d = (double)((zz << 4) | z);
        add(out, ST_Q_WAYPOINT_DISTANCE, ((y & 1) ? d / 100.0 : d / 10.0) * ST_NM_M);
    }
}

/* 82 (Knauf, SignalK): 82 05 XX xx YY yy ZZ zz, four 6-bit characters
 * (0x30..0x6F) with each complement byte after its byte. Only the low nibble
 * of byte 1 is the length. Leading '0's are removed (at least one character
 * stays). SignalK also strips trailing '0's; we do not, since that would
 * shorten names such as WP10. Not verified against a bus capture. */
static void decode_waypoint_name(const uint8_t *b, st_decoded_t *out)
{
    const unsigned xx = b[2], yy = b[4], zz = b[6];
    char c[4];
    size_t skip = 0;

    if (b[3] != (uint8_t)(0xFF - b[2]) || b[5] != (uint8_t)(0xFF - b[4]) || b[7] != (uint8_t)(0xFF - b[6])) {
        out->flags |= ST_DF_INVALID;
        return;
    }
    c[0] = (char)((xx & 0x3F) + 0x30);
    c[1] = (char)((yy & 0x0F) * 4 + (xx & 0xC0) / 64 + 0x30);
    c[2] = (char)((zz & 0x03) * 16 + (yy & 0xF0) / 16 + 0x30);
    c[3] = (char)((zz & 0xFC) / 4 + 0x30);
    while (skip < 3 && c[skip] == '0') skip++;
    add_text(out, ST_Q_WAYPOINT_NAME, c + skip, 4 - skip);
}

/* Degrees from whole degrees and minutes in 1/divisor, signed: false when the
 * minutes are 60 or more or the result is beyond max_deg. +0.0 for zero, never -0.0. */
static bool coord(unsigned deg, unsigned min_raw, unsigned divisor, bool negative, double max_deg, double *out)
{
    double v;
    if (min_raw >= 60 * divisor) return false;
    v = (double)deg + (double)min_raw / (double)divisor / 60.0;
    if (v > max_deg) return false;
    *out = (negative && v != 0.0) ? -v : v;
    return true;
}

/* 50 (latitude) and 51 (longitude), Knauf and SignalK: XX degrees +
 * (YYYY & 0x7FFF)/100 minutes, YYYY little-endian. Bit 15: 50 south, 51 east
 * (so a clear bit is west). Out of range: nothing decoded, ST_DF_INVALID. Not
 * verified against a bus capture. */
static void decode_coord(const uint8_t *b, st_decoded_t *out)
{
    const bool lat = b[0] == 0x50;
    const bool bit15 = (le16(&b[3]) & 0x8000) != 0;
    double v;
    if (!coord(b[2], le16(&b[3]) & 0x7FFF, 100, lat ? bit15 : !bit15, lat ? 90.0 : 180.0, &v)) {
        out->flags |= ST_DF_INVALID;
        return;
    }
    add(out, lat ? ST_Q_LATITUDE : ST_Q_LONGITUDE, v);
}

/* 58 (Knauf): 58 Z5 LA XX YY LO QQ RR, both halves big-endian thousandths of
 * a minute; Z&1 south, Z&2 east. Both must be in range or neither is
 * decoded. Not verified against a bus capture. */
static void decode_position_raw(const uint8_t *b, st_decoded_t *out)
{
    const unsigned z = b[1] >> 4;
    double lat, lon;
    if (!coord(b[2], ((unsigned)b[3] << 8) | b[4], 1000, (z & 1) != 0, 90.0, &lat) ||
        !coord(b[5], ((unsigned)b[6] << 8) | b[7], 1000, (z & 2) == 0, 180.0, &lon)) {
        out->flags |= ST_DF_INVALID;
        return;
    }
    add(out, ST_Q_LATITUDE_RAW, lat);
    add(out, ST_Q_LONGITUDE_RAW, lon);
}

/* 54 (Knauf, SignalK): 54 T1 RS HH. Hour HH, minute (RS & 0xFC)/4, second
 * ((S << 4) | T) & 0x3F with S the low nibble of RS and T the high nibble of
 * byte 1. UTC. Not verified against a bus capture. */
static void decode_time(const uint8_t *b, st_decoded_t *out)
{
    const unsigned h = b[3], m = (b[2] & 0xFC) / 4;
    const unsigned s = (((unsigned)(b[2] & 0x0F) << 4) | (b[1] >> 4)) & 0x3F;
    if (h > 23 || m > 59 || s > 59) {
        out->flags |= ST_DF_INVALID;
        return;
    }
    add_time(out, h, m, s);
}

/* 56 (Knauf, SignalK): 56 M1 DD YY. Month M (high nibble of byte 1), day DD,
 * year 2000 + YY. The day must exist in that month. Not verified against a
 * bus capture. */
static void decode_date(const uint8_t *b, st_decoded_t *out)
{
    static const uint8_t dim[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    const unsigned month = b[1] >> 4, day = b[2], year = 2000u + b[3];
    unsigned max_day;
    if (month < 1 || month > 12) {
        out->flags |= ST_DF_INVALID;
        return;
    }
    max_day = dim[month - 1];
    if (month == 2 && (year % 4) == 0 && ((year % 100) != 0 || (year % 400) == 0)) max_day = 29;
    if (day < 1 || day > max_day) {
        out->flags |= ST_DF_INVALID;
        return;
    }
    add_date(out, year, month, day);
}

/* A5 has several forms and lengths. Only A5 57 (10 bytes, Knauf):
 * A5 57 QQ HH ?? AA GG ZZ YY DD is decoded, each part only when its valid bit
 * is set; anything else is not an error. Not verified against a bus capture. */
static void decode_gps_fix(const uint8_t *b, uint8_t len, st_decoded_t *out)
{
    unsigned qq, hh;
    if (len != 10 || b[1] != 0x57) return;
    qq = b[2];
    hh = b[3];
    if (hh & 0x02) add(out, ST_Q_SATELLITES, (double)((qq & 0xE0) / 16 + (hh & 0x01)));
    if (qq & 0x10) add(out, ST_Q_GNSS_QUALITY, (double)(qq & 0x0F));
    if (hh & 0x80) add(out, ST_Q_HDOP_RAW, (double)(hh & 0x7C));
}

/* n bytes of text: printable ASCII (0x20..0x7E), then only 0 bytes (unused).
 * Returns the number of characters, or -1 for any other byte, or for a 0
 * followed by a character. */
static int ascii_text(const uint8_t *b, size_t n)
{
    size_t len = 0;
    while (len < n && b[len] >= 0x20 && b[len] <= 0x7E) len++;
    for (size_t i = len; i < n; i++) {
        if (b[i] != 0) return -1;
    }
    return (int)len;
}

/* A1 (Knauf): A1 XD 49 49 GG HH II JJ C1 C2 C3 C4 C5 C6 C7 C8, destination
 * waypoint. X: 0 = the whole name, 1 = first record (one more follows), 3 =
 * last record. GG..JJ = last four characters of the name (the same in both
 * records), C1..C8 = this record's part of the name, unused bytes 0. Bytes 2
 * and 3 are ignored. A part must have at least one character. Joining the
 * records is up to the adapter. Not verified against a bus capture. */
static void decode_destination(const uint8_t *b, st_decoded_t *out)
{
    const unsigned x = b[1] >> 4;
    const int key = ascii_text(&b[4], 4), part = ascii_text(&b[8], 8);
    if ((x != ST_DEST_SINGLE && x != ST_DEST_FIRST && x != ST_DEST_LAST) || key < 0 || part < 1) {
        out->flags |= ST_DF_INVALID;
        return;
    }
    add_text(out, ST_Q_DEST_NAME_PART, (const char *)&b[8], (size_t)part);
    add_code(out, ST_Q_DEST_NAME_RECORD, (int32_t)x);
    add_text(out, ST_Q_DEST_NAME_KEY, (const char *)&b[4], (size_t)key);
}

/* A2 (Knauf): A2 X4 00 WW XX YY ZZ, arrival. X&2 = perpendicular passed, X&4
 * = arrival circle entered (as flags); WW..ZZ = last four characters of the
 * waypoint's name. Byte 2 and the other bits of X are ignored. Not verified
 * against a bus capture. */
static void decode_arrival(const uint8_t *b, st_decoded_t *out)
{
    const unsigned x = b[1] >> 4;
    const int id = ascii_text(&b[3], 4);
    if (id < 0) {
        out->flags |= ST_DF_INVALID;
        return;
    }
    if (x & 2) out->flags |= ST_DF_PERPENDICULAR_PASSED;
    if (x & 4) out->flags |= ST_DF_ARRIVAL_CIRCLE;
    add_text(out, ST_Q_ARRIVAL_WAYPOINT, (const char *)&b[3], (size_t)id);
}

/* 66 (Knauf): 66 00 XY, wind alarm. X: 8 apparent angle low, 4 apparent
 * angle high, 2 apparent speed low, 1 apparent speed high; Y the same for
 * true wind. XY = 00: the alarm ended (sent once). Published as one code,
 * ST_WA_* bits (X in the high nibble). A high nibble in byte 1 is not a form
 * Knauf knows: rejected. Not verified against a bus capture. */
static void decode_wind_alarm(const uint8_t *b, st_decoded_t *out)
{
    if (b[1] != 0x00) {
        out->flags |= ST_DF_INVALID;
        return;
    }
    add_code(out, ST_Q_WIND_ALARM, (int32_t)b[2]);
}

/* 68 (Knauf): 68 X1 YY 00, alarm acknowledged at an instrument (ST80: YY 01
 * or 03; ST40 wind: 68 41 15 00). X is the alarm, st_alarm_ack_t (1..B); any
 * other X is rejected. YY and byte 3 are not understood and ignored. Not
 * verified against a bus capture. */
static void decode_alarm_ack(const uint8_t *b, st_decoded_t *out)
{
    const unsigned x = b[1] >> 4;
    if (x < ST_ACK_SHALLOW || x > ST_ACK_AWA_LOW) {
        out->flags |= ST_DF_INVALID;
        return;
    }
    add_code(out, ST_Q_ALARM_ACK, (int32_t)x);
}

/* 9E (Knauf): 9E FC 49 49 03 XX AA BB YY OO PP GG HH II JJ, waypoint
 * definition. Real devices send 16 bytes, 9E FD 00 00 00 ... JJ KK (a
 * Raymarine plotter in the spirit_ap bus log, a SeaTalk-to-SeaTalkNG
 * converter in the OpenCPN wiki); KK is not a simple checksum and is ignored.
 * Both lengths are accepted. XX latitude degrees + (AA + (BB & 0x1F) * 256) /
 * 100 minutes, BB & 0x80 south; YY longitude degrees + (OO + (PP & 0x1F) *
 * 256) / 100 minutes, PP & 0x80 east (clear: west); GG..JJ the last four
 * characters of the name. Knauf calls the minutes "min&sec" without a scale:
 * 1/100 minute is from the spirit_ap capture, where it puts the waypoint at
 * the distance and bearing the plotter's own 85 gives, and from the OpenCPN
 * wiki ("min*100"). Rejected: minutes of 60 or more, beyond 90 / 180
 * degrees, or a name that is not printable ASCII. Bytes 2 to 4 and the other
 * bits of BB and PP are ignored. */
static void decode_waypoint_def(const uint8_t *b, st_decoded_t *out)
{
    const int id = ascii_text(&b[11], 4);
    double lat, lon;
    if (id < 0 || !coord(b[5], b[6] + (b[7] & 0x1Fu) * 256u, 100, (b[7] & 0x80) != 0, 90.0, &lat) ||
        !coord(b[8], b[9] + (b[10] & 0x1Fu) * 256u, 100, (b[10] & 0x80) == 0, 180.0, &lon)) {
        out->flags |= ST_DF_INVALID;
        return;
    }
    add_text(out, ST_Q_WAYPOINT_DEF_ID, (const char *)&b[11], (size_t)id);
    add(out, ST_Q_WAYPOINT_DEF_LATITUDE, lat);
    add(out, ST_Q_WAYPOINT_DEF_LONGITUDE, lon);
}

st_dec_status_t st_codec_decode(const uint8_t *b, uint8_t len, st_decoded_t *out)
{
    const st_dgram_info_t *info;
    if (!b || !out || len < 1) return ST_DEC_UNKNOWN;
    memset(out, 0, sizeof(*out));

    info = st_codec_info(b[0]);
    if (!info || !info->can_decode) return ST_DEC_UNKNOWN;
    if (info->len != 0 && len != info->len) return ST_DEC_BAD_LENGTH; /* 0: the decoder checks */

    switch (b[0]) {
    case 0x00: {
        int y = b[2] >> 4, z = b[2] & 0x0F;
        if (y & 8) out->flags |= ST_DF_ANCHOR_ALARM;
        if (y & 4) out->flags |= ST_DF_DISPLAY_METRIC;
        if (z & 2) out->flags |= ST_DF_DEEP_ALARM;
        if (z & 1) out->flags |= ST_DF_SHALLOW_ALARM;
        if (z & 4) {
            out->flags |= ST_DF_SENSOR_DEFECTIVE;
        } else {
            add(out, ST_Q_DEPTH_BELOW_TRANSDUCER, (double)le16(&b[3]) / 10.0 * ST_FT_M);
        }
        break;
    }
    case 0x10: {
        double deg = (double)(((unsigned)b[2] << 8) | b[3]) / 2.0;
        if (deg > 180.0) deg -= 360.0;
        add(out, ST_Q_WIND_ANGLE_APPARENT, deg_to_rad(deg));
        break;
    }
    case 0x11: {
        double v = (double)(b[2] & 0x7F) + (double)(b[3] & 0x0F) / 10.0;
        if (b[2] & 0x80) {
            out->flags |= ST_DF_UNIT_MS;
            add(out, ST_Q_WIND_SPEED_APPARENT, v);
        } else {
            add(out, ST_Q_WIND_SPEED_APPARENT, v * ST_KN_MS);
        }
        break;
    }
    case 0x20:
        add(out, ST_Q_SPEED_THROUGH_WATER, (double)le16(&b[2]) / 10.0 * ST_KN_MS);
        break;
    case 0x21: {
        unsigned v = (unsigned)b[2] | ((unsigned)b[3] << 8) | ((unsigned)(b[4] & 0x0F) << 16);
        add(out, ST_Q_TRIP_LOG, (double)v / 100.0 * ST_NM_M);
        break;
    }
    case 0x22:
        add(out, ST_Q_TOTAL_LOG, (double)le16(&b[2]) / 10.0 * ST_NM_M);
        break;
    case 0x23:
        if ((b[1] >> 4) & 4) {
            out->flags |= ST_DF_SENSOR_DEFECTIVE;
        } else {
            add(out, ST_Q_WATER_TEMPERATURE, (double)(int8_t)b[2] + ST_K_OFFSET);
        }
        break;
    case 0x25: {
        unsigned z = (unsigned)(b[1] >> 4);
        unsigned tot = (unsigned)b[2] | ((unsigned)b[3] << 8) | (z << 16);
        unsigned trp = (unsigned)b[4] | ((unsigned)b[5] << 8) | ((unsigned)(b[6] & 0x0F) << 16);
        add(out, ST_Q_TOTAL_LOG, (double)tot / 10.0 * ST_NM_M);
        add(out, ST_Q_TRIP_LOG, (double)trp / 100.0 * ST_NM_M);
        break;
    }
    case 0x26: {
        int d = b[6] >> 4, e = b[6] & 0x0F;
        if (e & 2) out->flags |= ST_DF_UNIT_MPH;
        if (!(d & 4)) {
            out->flags |= ST_DF_INVALID;
        } else {
            double v = (double)le16(&b[2]) / 100.0;
            add(out, ST_Q_SPEED_THROUGH_WATER, v * ((e & 2) ? ST_MPH_MS : ST_KN_MS));
        }
        break;
    }
    case 0x27:
        add(out, ST_Q_WATER_TEMPERATURE,
            ((double)le16(&b[2]) - 100.0) / 10.0 + ST_K_OFFSET);
        break;
    case 0x30:
        add(out, ST_Q_LAMP_LEVEL, (double)((b[2] & 0x0C) >> 2));
        break;
    case 0x52:
        add(out, ST_Q_SPEED_OVER_GROUND, (double)le16(&b[2]) / 10.0 * ST_KN_MS);
        break;
    case 0x53:
        add(out, ST_Q_COURSE_OVER_GROUND_MAGNETIC, heading_rad(heading_deg_53(b)));
        break;
    case 0x50:
    case 0x51:
        decode_coord(b, out);
        break;
    case 0x54:
        decode_time(b, out);
        break;
    case 0x56:
        decode_date(b, out);
        break;
    case 0x57:
        add(out, ST_Q_SATELLITES, (double)(b[1] >> 4));
        add(out, ST_Q_HDOP_RAW, (double)b[2]); /* scale unknown: raw */
        break;
    case 0x58:
        decode_position_raw(b, out);
        break;
    case 0x82:
        decode_waypoint_name(b, out);
        break;
    case 0x36:
        /* 36 00 01 (Knauf): cancel man overboard. Only that exact form: a
         * false cancel would lose a man overboard. */
        if (b[1] == 0x00 && b[2] == 0x01) {
            out->flags |= ST_DF_MOB_CANCEL;
        } else {
            out->flags |= ST_DF_INVALID;
        }
        break;
    case 0x66:
        decode_wind_alarm(b, out);
        break;
    case 0x68:
        decode_alarm_ack(b, out);
        break;
    case 0x6E:
        /* 6E 07 00 00 00 00 00 00 00 00 (Knauf, from an ST80): man
         * overboard. The other bytes are ignored on purpose: a man overboard
         * is never dropped for a byte whose meaning is unknown. */
        out->flags |= ST_DF_MOB;
        break;
    case 0x83:
        /* 83 07 XX 00 00 00 00 80 00 00, course computer status (a bus
         * capture, spirit_ap; Knauf prints 11 bytes, 83 07 XX 00 00 00 00 00
         * 80 00 00, one more than attribute 07 allows: both lengths are
         * accepted; st_link cuts at the attribute, so an 11th byte would
         * arrive as a stray). XX (ST_PF_*): Knauf 0 cleared (also once after
         * power-up), 1 auto release error, 8 drive stopped; the capture shows
         * 02 / 06 while a turn onto the track waits for confirmation, 4 the
         * turn to port (as dotnet/iot reads it). Only XX is read: a failure
         * is never dropped for a byte whose meaning is unknown. */
        if (len != 10 && len != 11) return ST_DEC_BAD_LENGTH;
        add_code(out, ST_Q_PILOT_FAILURE, (int32_t)b[2]);
        break;
    case 0x84:
        if (b[5] & 4) out->flags |= ST_DF_OFF_COURSE;
        if (b[5] & 8) out->flags |= ST_DF_WIND_SHIFT;
        decode_autopilot(b, out);
        break;
    case 0x95:
        decode_autopilot(b, out);
        break;
    case 0x85:
        decode_waypoint_nav(b, out);
        break;
    case 0x89:
        add(out, ST_Q_HEADING_MAGNETIC, heading_rad(heading_deg_53(b)));
        break;
    case 0x99:
        /* XX = signed degrees, positive = west; Signal K is east positive.
         * Negated as an integer: a double -0.0 would be published for 0. */
        add(out, ST_Q_MAGNETIC_VARIATION, deg_to_rad((double)(-(int)(int8_t)b[2])));
        break;
    case 0x9E:
        if (len != 15 && len != 16) return ST_DEC_BAD_LENGTH;
        decode_waypoint_def(b, out);
        break;
    case 0x9C:
        add(out, ST_Q_HEADING_MAGNETIC, heading_rad(heading_deg_9c(b, out)));
        add(out, ST_Q_RUDDER_ANGLE, deg_to_rad((double)(int8_t)b[3]));
        break;
    case 0xA5:
        decode_gps_fix(b, len, out);
        break;
    case 0xA1:
        decode_destination(b, out);
        break;
    case 0xA2:
        decode_arrival(b, out);
        break;
    default:
        return ST_DEC_UNKNOWN;
    }
    return ST_DEC_OK;
}

/* ---------------------------------------------------------------- encode */

/* Round to nearest, halves away from zero, with a tiny bias so that values
 * like 18.5 that went through SI conversions still round as intended. */
static long long rnd(double x)
{
    return llround(x + (x < 0 ? -1e-9 : 1e-9));
}

/* Round and clamp to 0..max; NaN and negatives give 0. */
static unsigned clampu(double x, unsigned max)
{
    if (!(x > 0.0)) return 0;
    if (x >= (double)max) return max;
    {
        long long r = rnd(x);
        if (r < 0) return 0;
        if (r > (long long)max) return max;
        return (unsigned)r;
    }
}

static double rad_to_deg(double rad) { return rad * 180.0 / ST_PI; }

/* Degrees normalised into [0, 360). Non-finite input gives 0. */
static double deg_norm(double rad)
{
    double d;
    if (!isfinite(rad)) return 0.0;
    d = fmod(rad_to_deg(rad), 360.0);
    if (d < 0.0) d += 360.0;
    return d;
}

/* Heading nibble/byte pair per the emulator's encodeHeading. */
static void enc_heading(double rad, unsigned odd_flag, uint8_t *u_out, uint8_t *vw_out)
{
    unsigned h = (unsigned)(rnd(deg_norm(rad)) % 360);
    unsigned u = h / 90, rem = h % 90;
    unsigned vw = (rem / 2) & 0x3F;
    if (rem & 1) u |= odd_flag;
    *u_out = (uint8_t)u;
    *vw_out = (uint8_t)vw;
}

static void put16(uint8_t *p, unsigned v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
}

/* Whole degrees and hundredths of a minute of |deg|, rounded: 59.995 minutes
 * carries into the degree. */
static void split_deg_min(double deg_abs, unsigned *d, unsigned *m100)
{
    double whole = floor(deg_abs);
    long long m = rnd((deg_abs - whole) * 6000.0);
    if (m >= 6000) {
        m -= 6000;
        whole += 1.0;
    }
    *d = (unsigned)whole;
    *m100 = (unsigned)m;
}

/* 50 / 51: inverse of decode_coord. Zero is north / east, as the decoder
 * reads it. False for a value out of range (the slot stays silent). */
static bool enc_coord(bool lat, double v, uint8_t *out)
{
    const double max = lat ? 90.0 : 180.0;
    unsigned d, m100;
    bool neg = v < 0.0;
    if (fabs(v) > max) return false;
    split_deg_min(fabs(v), &d, &m100);
    if (d == 0 && m100 == 0) neg = false;
    out[1] = 0x02;
    out[2] = (uint8_t)d;
    put16(&out[3], m100 | ((lat ? neg : !neg) ? 0x8000u : 0u));
    return true;
}

/* Seconds since 1970 (UTC, whole seconds, floor) of a value that must be
 * finite and in 1970..~5000; false otherwise. */
static bool unix_s(double v, long long *s)
{
    if (!(v >= 0.0) || v > 1e11) return false;
    *s = (long long)floor(v);
    return true;
}

/* Civil date of a day count since 1970-01-01 (proleptic Gregorian). */
static void civil_from_days(long long z, long long *y, unsigned *m, unsigned *d)
{
    long long era, yoe, doy, doe, mp;
    z += 719468;
    era = z / 146097; /* z >= 0 here */
    doe = z - era * 146097;
    yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    mp = (5 * doy + 2) / 153;
    *d = (unsigned)(doy - (153 * mp + 2) / 5 + 1);
    *m = (unsigned)(mp < 10 ? mp + 3 : mp - 9);
    *y = yoe + era * 400 + (*m <= 2 ? 1 : 0);
}

bool st_codec_name4(const char *text, char out[5])
{
    const unsigned char *p, *end;
    char last[4];
    size_t n = 0, keep, i;
    if (out) out[0] = '\0';
    if (!text || !out) return false;
    p = (const unsigned char *)text;
    end = p + strlen(text);
    while (p < end && *p == ' ') p++;
    while (end > p && end[-1] == ' ') end--;
    for (; p < end; p++) {
        unsigned c = *p;
        if (c >= 0x80 && c < 0xC0) continue; /* UTF-8 continuation: part of the character before */
        if (c >= 'a' && c <= 'z') c -= 'a' - 'A';
        if (c < 0x30 || c > 0x6F) c = (unsigned char)ST_CODEC_NAME_SUBST;
        last[n % 4] = (char)c;
        n++;
    }
    if (n == 0) return false;
    keep = n < 4 ? n : 4;
    for (i = 0; i < 4 - keep; i++) out[i] = '0';
    for (i = 0; i < keep; i++) out[4 - keep + i] = last[(n - keep + i) % 4];
    out[4] = '\0';
    return true;
}

bool st_codec_lead(uint8_t cmd, uint8_t *lead)
{
    if (cmd != 0x82) return false;
    if (lead) *lead = 0x85;
    return true;
}

/* 85: inverse of decode_waypoint_nav, each field only when its value is there
 * (see st_codec.h). Not verified against a bus capture or an autopilot. */
static bool enc_waypoint_nav(st_value_get_fn get, void *arg, uint8_t *out)
{
    double xte = 0.0, brg = 0.0, dist = 0.0;
    unsigned x = 0, h = 0, u = 0, d = 0, y = 0, f = 0;

    if (get(ST_Q_CROSS_TRACK_ERROR, &xte, arg) && isfinite(xte)) {
        x = clampu(fabs(xte) / ST_NM_M * 100.0, 0xFFF);
        if (xte < 0.0 && x > 0) y |= 4; /* left of the track: steer right */
        f |= 1;
        if (x >= 30) f |= 8;            /* 0.3 nm or more */
    }
    if (get(ST_Q_WAYPOINT_BEARING_MAGNETIC, &brg, arg) && isfinite(brg)) {
        f |= 2;
    } else if (get(ST_Q_WAYPOINT_BEARING_TRUE, &brg, arg) && isfinite(brg)) {
        f |= 2;
        u = 8;
    }
    if (f & 2) {
        h = (unsigned)(rnd(deg_norm(brg) * 2.0) % 720); /* half degrees */
        u |= h / 180;
        h %= 180;
    }
    if (get(ST_Q_WAYPOINT_DISTANCE, &dist, arg) && isfinite(dist) && dist >= 0.0) {
        /* Knauf: 1/100 nm (Y & 1) below 10 nm, else 1/10 nm. The range is checked
         * on the value itself, not the rounded one: 9.996 nm goes in 1/100 nm as
         * 10.00, 409.54 nm is left out. 1e-9 absorbs the m <-> nm conversion. */
        const double nm = dist / ST_NM_M;
        if (nm < 10.0 - 1e-9) {
            d = clampu(nm * 100.0, 0xFFF);
            y |= 1;
            f |= 4;
        } else if (nm <= 409.5 + 1e-9) {
            d = clampu(nm * 10.0, 0xFFF);
            f |= 4;
        }
    }
    /* Knauf: F = 2, 4, 6, 8 (no cross-track error) cause data errors on the
     * receivers; F = 1, 3, 5, 7 (| 8) are the valid ones. No XTE, no 85. */
    if (!(f & 1)) return false;
    out[1] = (uint8_t)(((x & 0xF) << 4) | 0x06);
    out[2] = (uint8_t)(x >> 4);
    out[3] = (uint8_t)(((h & 0xF) << 4) | u);
    out[4] = (uint8_t)(((d & 0xF) << 4) | (h >> 4));
    out[5] = (uint8_t)(d >> 4);
    out[6] = (uint8_t)((y << 4) | f);
    out[7] = 0x00;
    out[8] = (uint8_t)(0xFF - out[6]);
    return true;
}

/* 82: inverse of decode_waypoint_name, byte 1 = 05. */
static bool enc_waypoint_name(st_text_get_fn get_text, void *arg, uint8_t *out)
{
    const char *t = NULL;
    char c[5];
    unsigned v[4], i;
    if (!get_text || !get_text(ST_Q_WAYPOINT_NAME, &t, arg) || !st_codec_name4(t, c)) return false;
    for (i = 0; i < 4; i++) v[i] = (unsigned)(unsigned char)c[i] - 0x30;
    out[1] = 0x05;
    out[2] = (uint8_t)(v[0] | ((v[1] & 3) << 6));
    out[4] = (uint8_t)((v[1] >> 2) | ((v[2] & 0xF) << 4));
    out[6] = (uint8_t)((v[2] >> 4) | (v[3] << 2));
    out[3] = (uint8_t)(0xFF - out[2]);
    out[5] = (uint8_t)(0xFF - out[4]);
    out[7] = (uint8_t)(0xFF - out[6]);
    return true;
}

/* A missing or non-finite (NaN, inf) required value keeps the slot silent:
 * a display must go blank rather than show 0 (spec 5.2 rule 7). */
#define NEED(q, var)                                                 \
    do {                                                             \
        if (!get((q), &(var), arg) || !isfinite(var)) return 0;      \
    } while (0)

uint8_t st_codec_encode_lamp(int level, uint8_t out[3])
{
    if (!out || level < 0 || level > ST_CODEC_LAMP_MAX) return 0;
    out[0] = 0x30;
    out[1] = 0x00; /* Knauf's X0 with X = 0; the ST50 sends 70 (an open bench question) */
    out[2] = (uint8_t)(level << 2);
    return 3;
}

static const struct {
    uint8_t key;
    const char *name;
} k_ap_keys[] = {
    {ST_AP_KEY_AUTO, "auto"},          {ST_AP_KEY_STANDBY, "standby"},   {ST_AP_KEY_TRACK, "track"},
    {ST_AP_KEY_MINUS_1, "-1"},         {ST_AP_KEY_MINUS_10, "-10"},      {ST_AP_KEY_PLUS_1, "+1"},
    {ST_AP_KEY_PLUS_10, "+10"},        {ST_AP_KEY_TACK_PORT, "tack_port"}, {ST_AP_KEY_TACK_STARBOARD, "tack_starboard"},
    {ST_AP_KEY_WIND, "wind"},
};

const char *st_codec_ap_key_name(int key)
{
    for (size_t i = 0; i < sizeof k_ap_keys / sizeof k_ap_keys[0]; i++) {
        if (k_ap_keys[i].key == key) return k_ap_keys[i].name;
    }
    return NULL;
}

bool st_codec_ap_key_valid(int key)
{
    return st_codec_ap_key_name(key) != NULL;
}

uint8_t st_codec_encode_ap_key(int key, uint8_t out[4])
{
    if (!out || !st_codec_ap_key_valid(key)) return 0;
    out[0] = 0x86;
    out[1] = (uint8_t)((ST_CODEC_AP_KEY_SOURCE << 4) | 0x01);
    out[2] = (uint8_t)key;
    out[3] = (uint8_t)(0xFF - key); /* computed, never copied from a table */
    return 4;
}

bool st_codec_parse_ap_key(const uint8_t *b, uint8_t len, uint8_t *source, uint8_t *key)
{
    if (!b || len != 4 || b[0] != 0x86 || (b[1] & 0x0F) != 0x01 || b[3] != (uint8_t)(0xFF - b[2])) return false;
    if (source) *source = (uint8_t)(b[1] >> 4);
    if (key) *key = b[2];
    return true;
}

uint8_t st_codec_encode(uint8_t cmd, st_value_get_fn get, void *arg, uint8_t *out)
{
    return st_codec_encode_ex(cmd, get, NULL, arg, out);
}

uint8_t st_codec_encode_ex(uint8_t cmd, st_value_get_fn get, st_text_get_fn get_text, void *arg, uint8_t *out)
{
    const st_dgram_info_t *info = st_codec_info(cmd);
    double a = 0.0, b2 = 0.0;
    if (!info || !info->can_encode || !get || !out) return 0;

    switch (cmd) {
    case 0x00:
        NEED(ST_Q_DEPTH_BELOW_TRANSDUCER, a);
        out[1] = 0x02;
        out[2] = 0x00;
        put16(&out[3], clampu(a / ST_FT_M * 10.0, 0xFFFF));
        break;
    case 0x10: {
        unsigned v;
        NEED(ST_Q_WIND_ANGLE_APPARENT, a);
        v = (unsigned)(rnd(deg_norm(a) * 2.0) % 720);
        out[1] = 0x01;
        out[2] = (uint8_t)(v >> 8);
        out[3] = (uint8_t)(v & 0xFF);
        break;
    }
    case 0x11: {
        unsigned tenths, whole;
        NEED(ST_Q_WIND_SPEED_APPARENT, a);
        tenths = clampu(a / ST_KN_MS * 10.0, 0xFFFFFF);
        whole = tenths / 10;
        out[1] = 0x01;
        if (whole > 0x7F) {
            out[2] = 0x7F;
            out[3] = 9;
        } else {
            out[2] = (uint8_t)whole;
            out[3] = (uint8_t)(tenths % 10);
        }
        break;
    }
    case 0x20:
        NEED(ST_Q_SPEED_THROUGH_WATER, a);
        out[1] = 0x01;
        put16(&out[2], clampu(a / ST_KN_MS * 10.0, 0xFFFF));
        break;
    case 0x21: {
        unsigned v;
        NEED(ST_Q_TRIP_LOG, a);
        v = clampu(a / ST_NM_M * 100.0, 0xFFFFF);
        out[1] = 0x02;
        put16(&out[2], v & 0xFFFF);
        out[4] = (uint8_t)((v >> 16) & 0x0F);
        break;
    }
    case 0x22:
        NEED(ST_Q_TOTAL_LOG, a);
        /* Above 6553.5 nm 22 cannot carry the total: not sent rather than a
         * clamped (too low) value; 25 carries it. */
        if (!(a / ST_NM_M * 10.0 < 65535.5)) return 0;
        out[1] = 0x02;
        put16(&out[2], clampu(a / ST_NM_M * 10.0, 0xFFFF));
        out[4] = 0x00;
        break;
    case 0x23: {
        double c, f;
        long long ci;
        NEED(ST_Q_WATER_TEMPERATURE, a);
        c = a - ST_K_OFFSET;
        f = c * 9.0 / 5.0 + 32.0;
        if (!(c > -128.0)) ci = -128;
        else if (c >= 127.0) ci = 127;
        else ci = rnd(c);
        out[1] = 0x01;
        out[2] = (uint8_t)(int8_t)ci;
        out[3] = (uint8_t)clampu(f, 255);
        break;
    }
    case 0x25: {
        unsigned tot, trp;
        NEED(ST_Q_TOTAL_LOG, a);
        NEED(ST_Q_TRIP_LOG, b2);
        tot = clampu(a / ST_NM_M * 10.0, 0xFFFFF);
        trp = clampu(b2 / ST_NM_M * 100.0, 0xFFFFF);
        out[1] = (uint8_t)((((tot >> 16) & 0xF) << 4) | 0x04);
        put16(&out[2], tot & 0xFFFF);
        put16(&out[4], trp & 0xFFFF);
        out[6] = (uint8_t)((trp >> 16) & 0x0F);
        break;
    }
    case 0x26: {
        unsigned v;
        NEED(ST_Q_SPEED_THROUGH_WATER, a);
        v = clampu(a / ST_KN_MS * 100.0, 0xFFFF);
        out[1] = 0x04;
        put16(&out[2], v);
        put16(&out[4], v);
        out[6] = 0x40;
        break;
    }
    case 0x27:
        NEED(ST_Q_WATER_TEMPERATURE, a);
        out[1] = 0x01;
        put16(&out[2], clampu((a - ST_K_OFFSET) * 10.0 + 100.0, 0xFFFF));
        break;
    case 0x52:
        NEED(ST_Q_SPEED_OVER_GROUND, a);
        out[1] = 0x01;
        put16(&out[2], clampu(a / ST_KN_MS * 10.0, 0xFFFF));
        break;
    case 0x53: {
        uint8_t u, vw;
        NEED(ST_Q_COURSE_OVER_GROUND_MAGNETIC, a);
        enc_heading(a, ODD_53, &u, &vw);
        out[1] = (uint8_t)(u << 4);
        out[2] = vw;
        break;
    }
    case 0x89: {
        uint8_t u, vw;
        NEED(ST_Q_HEADING_MAGNETIC, a);
        enc_heading(a, ODD_89, &u, &vw);
        out[1] = (uint8_t)((u << 4) | 0x02);
        out[2] = vw;
        out[3] = 0x00;
        out[4] = 0x20;
        break;
    }
    case 0x9C: {
        uint8_t u, vw;
        int r = 0;
        NEED(ST_Q_HEADING_MAGNETIC, a);
        if (get(ST_Q_RUDDER_ANGLE, &b2, arg) && isfinite(b2)) {
            double d = rad_to_deg(b2);
            if (d > 127.0) d = 127.0;
            if (d < -127.0) d = -127.0;
            r = (int)rnd(d);
            if (r > 127) r = 127;
            if (r < -127) r = -127;
        }
        enc_heading(a, ODD_9C, &u, &vw);
        out[1] = (uint8_t)((u << 4) | 0x01);
        out[2] = vw;
        out[3] = (uint8_t)(int8_t)r;
        break;
    }
    case 0x50:
    case 0x51:
        NEED(cmd == 0x50 ? ST_Q_LATITUDE : ST_Q_LONGITUDE, a);
        if (!enc_coord(cmd == 0x50, a, out)) return 0;
        break;
    case 0x54: {
        long long t;
        unsigned sod, h, m, sec;
        NEED(ST_Q_TIME, a); /* unix seconds, see st_codec.h */
        if (!unix_s(a, &t)) return 0;
        sod = (unsigned)(t % 86400);
        h = sod / 3600;
        m = (sod % 3600) / 60;
        sec = sod % 60;
        out[1] = (uint8_t)(((sec & 0x0F) << 4) | 0x01);
        out[2] = (uint8_t)((m << 2) | (sec >> 4));
        out[3] = (uint8_t)h;
        break;
    }
    case 0x56: {
        long long t, y;
        unsigned mo, d;
        NEED(ST_Q_DATE, a); /* unix seconds, see st_codec.h */
        if (!unix_s(a, &t)) return 0;
        civil_from_days(t / 86400, &y, &mo, &d);
        if (y < 2000 || y > 2255) return 0; /* the year is one byte after 2000 */
        out[1] = (uint8_t)((mo << 4) | 0x01);
        out[2] = (uint8_t)d;
        out[3] = (uint8_t)(y - 2000);
        break;
    }
    case 0x99: {
        /* West positive on the bus. Negated as an integer: no -0. */
        long long r;
        double deg;
        NEED(ST_Q_MAGNETIC_VARIATION, a);
        deg = rad_to_deg(a);
        /* Clamped before rounding, so a huge value never overflows the integer.
         * -128 is not a variation: keep it symmetric. */
        if (deg > 127.0) deg = 127.0;
        if (deg < -127.0) deg = -127.0;
        r = rnd(deg);
        out[1] = 0x00;
        out[2] = (uint8_t)(int8_t)(-(int)r);
        break;
    }
    case 0x85:
        if (!enc_waypoint_nav(get, arg, out)) return 0;
        break;
    case 0x82:
        if (!enc_waypoint_name(get_text, arg, out)) return 0;
        break;
    default:
        return 0;
    }
    out[0] = cmd;
    return info->len;
}
