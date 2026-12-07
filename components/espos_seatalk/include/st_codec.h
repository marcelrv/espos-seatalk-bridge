/*
 * SPDX-FileCopyrightText: 2026 Marcel Verpaalen
 * SPDX-License-Identifier: Apache-2.0
 *
 * SeaTalk 1 codec (spec section 6): datagram bytes <-> neutral values.
 *
 * Pure C, no ESP-IDF, no Signal K: unit-tested on a PC (test/host).
 * Values are SI with Signal K's meaning and sign conventions:
 *   metres, m/s, radians, kelvin. Angles relative to the bow are -pi..pi
 *   (negative = port); headings/courses are 0..2pi. One exception: latitude
 *   and longitude are degrees (north and east positive), as in Signal K.
 * Adapters map quantities to Signal K paths or NMEA 0183 sentences.
 *
 * Formulas: Thomas Knauf, "SeaTalk Technical Reference" (seatalk2.htm).
 * Encoder byte layouts follow the st50-emulator, whose output the ST50
 * Multi displays correctly, with one deliberate difference: 89 uses the
 * odd-degree flag 0x8 (Knauf: (U & 0xC) / 8), not the emulator's 0x4.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Neutral quantities. Never renumber: the value is used in config. */
typedef enum {
    ST_Q_NONE = 0,
    ST_Q_DEPTH_BELOW_TRANSDUCER = 1, /* m      environment.depth.belowTransducer */
    ST_Q_WIND_ANGLE_APPARENT = 2,    /* rad    environment.wind.angleApparent (-pi..pi) */
    ST_Q_WIND_SPEED_APPARENT = 3,    /* m/s    environment.wind.speedApparent */
    ST_Q_SPEED_THROUGH_WATER = 4,    /* m/s    navigation.speedThroughWater */
    ST_Q_TRIP_LOG = 5,               /* m      navigation.trip.log */
    ST_Q_TOTAL_LOG = 6,              /* m      navigation.log */
    ST_Q_WATER_TEMPERATURE = 7,      /* K      environment.water.temperature */
    ST_Q_SPEED_OVER_GROUND = 8,      /* m/s    navigation.speedOverGround */
    ST_Q_COURSE_OVER_GROUND_MAGNETIC = 9, /* rad navigation.courseOverGroundMagnetic (0..2pi) */
    ST_Q_HEADING_MAGNETIC = 10,      /* rad    navigation.headingMagnetic (0..2pi) */
    ST_Q_RUDDER_ANGLE = 11,          /* rad    steering.rudderAngle (+ = starboard) */
    ST_Q_LAMP_LEVEL = 12,            /* 0..3   internal: display backlight level (not SI) */
    ST_Q_AUTOPILOT_TARGET_HEADING_MAGNETIC = 13, /* rad steering.autopilot.target.headingMagnetic (0..2pi) */
    ST_Q_AUTOPILOT_STATE = 14,       /* code   steering.autopilot.state (ST_V_CODE, st_autopilot_state_t) */
    ST_Q_MAGNETIC_VARIATION = 15,    /* rad    navigation.magneticVariation (+ = east, -pi..pi) */
    ST_Q_CROSS_TRACK_ERROR = 16,     /* m      navigation.courseRhumbline.crossTrackError (+ = boat is right of track, steer left) */
    ST_Q_WAYPOINT_BEARING_TRUE = 17, /* rad    navigation.courseRhumbline.nextPoint.bearingTrue (0..2pi) */
    ST_Q_WAYPOINT_BEARING_MAGNETIC = 18, /* rad navigation.courseRhumbline.nextPoint.bearingMagnetic (0..2pi) */
    ST_Q_WAYPOINT_DISTANCE = 19,     /* m      navigation.courseRhumbline.nextPoint.distance */
    ST_Q_WAYPOINT_NAME = 20,         /* text   navigation.courseRhumbline.nextPoint.ID (ST_V_TEXT) */
    ST_Q_LATITUDE = 21,              /* deg    latitude of navigation.position, filtered (50), + = north, no path: the adapter pairs it */
    ST_Q_LONGITUDE = 22,             /* deg    longitude of navigation.position, filtered (51), + = east, no path: the adapter pairs it */
    ST_Q_LATITUDE_RAW = 23,          /* deg    latitude, unfiltered (58), no path */
    ST_Q_LONGITUDE_RAW = 24,         /* deg    longitude, unfiltered (58), no path */
    ST_Q_TIME = 25,                  /* time   UTC time of day (54, ST_V_TIME), no path: the adapter pairs it with the date.
                                      * Bus direction (encoder): unix seconds, UTC, double (see below) */
    ST_Q_DATE = 26,                  /* date   UTC date (56, ST_V_DATE), no path. Bus direction: unix seconds, as TIME */
    ST_Q_SATELLITES = 27,            /* count  navigation.gnss.satellites */
    ST_Q_HDOP_RAW = 28,              /* raw    horizontal dilution as sent (57: byte, A5 57: HH & 0x7C), scale unknown, no path */
    ST_Q_GNSS_QUALITY = 29,          /* code   GPS signal quality (A5 57: QQ & 0x0F) as a number, no path */
    ST_Q_DEST_NAME_PART = 30,        /* text   destination name, one record of A1 (C1..C8), no path: the adapter
                                      * joins the records into navigation.courseRhumbline.nextPoint.name */
    ST_Q_DEST_NAME_RECORD = 31,      /* code   which record of the name this A1 is (ST_V_CODE, st_dest_record_t), no path */
    ST_Q_DEST_NAME_KEY = 32,         /* text   last four characters of the name (A1 GG..JJ), no path: joins records */
    ST_Q_ARRIVAL_WAYPOINT = 33,      /* text   waypoint of an arrival (A2 WW..ZZ), no path: in the notification message */
    ST_Q_WIND_ALARM = 34,            /* code   wind alarm bits (66 XY, ST_WA_*), no path: the adapter raises notifications */
    ST_Q_ALARM_ACK = 35,             /* code   alarm acknowledged at an instrument (68 X, st_alarm_ack_t), no path */
    ST_Q_WAYPOINT_DEF_ID = 36,       /* text   waypoint of a definition (9E GG..JJ, last four characters), no path */
    ST_Q_WAYPOINT_DEF_LATITUDE = 37, /* deg    its latitude (9E), + = north, no path: the adapter pairs it into
                                      * navigation.courseRhumbline.nextPoint.position */
    ST_Q_WAYPOINT_DEF_LONGITUDE = 38, /* deg   its longitude (9E), + = east, no path: paired as the latitude */
    ST_Q_PILOT_FAILURE = 39,         /* code   course computer status (83 XX, ST_PF_* bits; 0 = nothing), no path:
                                      * the adapter raises notifications */
    ST_Q_COUNT
} st_quantity_t;

/* Date and time towards the bus. The value store holds one double per
 * quantity, so the adapter stores the same unix time (seconds since 1970,
 * UTC; one Signal K navigation.datetime) in both ST_Q_TIME and ST_Q_DATE: 54
 * sends its time of day, 56 its civil date (years 2000..2255). The decoder
 * emits ST_V_TIME / ST_V_DATE parts instead; they never enter the value store.
 * Latitude and longitude are degrees both ways. */

/* Codes of ST_Q_AUTOPILOT_STATE (84, 95). Never renumber. */
typedef enum {
    ST_AP_STANDBY = 0,
    ST_AP_AUTO,
    ST_AP_WIND,
    ST_AP_ROUTE,
} st_autopilot_state_t;

/* Codes of ST_Q_DEST_NAME_RECORD (A1 X). Never renumber. */
typedef enum {
    ST_DEST_SINGLE = 0, /* the whole name */
    ST_DEST_FIRST = 1,  /* first part, one more record follows */
    ST_DEST_LAST = 3,   /* last part */
} st_dest_record_t;

/* Bits of ST_Q_WIND_ALARM (66 XY). Never renumber. XY = 0: the alarm ended. */
enum {
    ST_WA_TWS_HIGH = 0x01, /* true wind speed high */
    ST_WA_TWS_LOW = 0x02,  /* true wind speed low */
    ST_WA_TWA_HIGH = 0x04, /* true wind angle high */
    ST_WA_TWA_LOW = 0x08,  /* true wind angle low */
    ST_WA_AWS_HIGH = 0x10, /* apparent wind speed high */
    ST_WA_AWS_LOW = 0x20,  /* apparent wind speed low */
    ST_WA_AWA_HIGH = 0x40, /* apparent wind angle high */
    ST_WA_AWA_LOW = 0x80,  /* apparent wind angle low */
};

/* Codes of ST_Q_ALARM_ACK (68 X): which alarm was acknowledged. Never
 * renumber. */
typedef enum {
    ST_ACK_SHALLOW = 1,
    ST_ACK_DEEP = 2,
    ST_ACK_ANCHOR = 3,
    ST_ACK_TWS_HIGH = 4, /* Knauf: "True Wind High" */
    ST_ACK_TWS_LOW = 5,
    ST_ACK_TWA_HIGH = 6,
    ST_ACK_TWA_LOW = 7,
    ST_ACK_AWS_HIGH = 8, /* Knauf: "Apparent Wind high" */
    ST_ACK_AWS_LOW = 9,
    ST_ACK_AWA_HIGH = 10,
    ST_ACK_AWA_LOW = 11,
} st_alarm_ack_t;

/* Bits of ST_Q_PILOT_FAILURE (83 XX). Never renumber. Other bits are passed
 * on as received; their meaning is unknown. */
enum {
    ST_PF_AUTO_RELEASE = 0x01,  /* Knauf: auto release error (repeated once a second) */
    ST_PF_TURN_CONFIRM = 0x02,  /* the autopilot waits for TRACK to confirm a turn (bus capture, dotnet/iot) */
    ST_PF_TURN_PORT = 0x04,     /* with ST_PF_TURN_CONFIRM: the turn is to port, else to starboard */
    ST_PF_DRIVE_STOPPED = 0x08, /* Knauf: drive stopped */
};

/* What a value holds. NUMBER is 0, so a cleared value is the number 0. */
typedef enum {
    ST_V_NUMBER = 0, /* value */
    ST_V_CODE,       /* code: one of a fixed set, named by the adapter */
    ST_V_TEXT,       /* text: NUL-terminated, as received (not escaped) */
    ST_V_DATE,       /* date (UTC) */
    ST_V_TIME,       /* time (UTC) */
} st_value_kind_t;

#define ST_TEXT_MAX 8 /* longest text: one record of the waypoint name in A1 */

/* One decoded value; kind says which member is valid. The decoder has no
 * state: pairing parts from different datagrams (latitude with longitude,
 * date with time) is up to the adapter. */
typedef struct {
    st_quantity_t q;
    st_value_kind_t kind;
    union {
        double value;
        int32_t code;
        char text[ST_TEXT_MAX + 1];
        struct {
            uint16_t year; /* full year */
            uint8_t month; /* 1..12 */
            uint8_t day;   /* 1..31 */
        } date;
        struct {
            uint8_t hour, min, sec;
        } time;
    };
} st_value_t;

/* Flags reported by the decoder (st_decoded_t.flags). */
enum {
    ST_DF_SENSOR_DEFECTIVE = 0x0001, /* 00 Z&4, 23 Z&4: no value emitted */
    ST_DF_ANCHOR_ALARM = 0x0002,     /* 00 Y&8 */
    ST_DF_DEEP_ALARM = 0x0004,       /* 00 Z&2 */
    ST_DF_SHALLOW_ALARM = 0x0008,    /* 00 Z&1 */
    ST_DF_DISPLAY_METRIC = 0x0010,   /* 00 Y&4: display units only, value is still feet */
    ST_DF_UNIT_MS = 0x0020,          /* 11 XX&0x80: number is m/s, not knots */
    ST_DF_UNIT_MPH = 0x0040,         /* 26 E&2: number is mph, not knots */
    ST_DF_INVALID = 0x0080,          /* 26 D&4 == 0: current speed not valid; 85, 82: a check byte
                                      does not match its complement (then n = 0); 50, 51, 58, 54, 56:
                                      a value out of range (then n = 0); A1, A2: a character that is not
                                      printable ASCII, or an unknown record type (then n = 0, and no
                                      A2 flags); 36: not 36 00 01 (then no ST_DF_MOB_CANCEL); 66: a high
                                      nibble in byte 1; 68: an unknown alarm type (both then n = 0); 9E: a
                                      position out of range or a character that is not printable ASCII
                                      (then n = 0) */
    ST_DF_TURNING_RIGHT = 0x0100,    /* 9C, 84, 95 U&8 */
    ST_DF_OFF_COURSE = 0x0200,       /* 84 M&4 */
    ST_DF_WIND_SHIFT = 0x0400,       /* 84 M&8 */
    ST_DF_PERPENDICULAR_PASSED = 0x0800, /* A2 X&2: the perpendicular of the waypoint was passed */
    ST_DF_ARRIVAL_CIRCLE = 0x1000,   /* A2 X&4: the arrival circle was entered */
    ST_DF_MOB = 0x2000,              /* 6E: man overboard */
    ST_DF_MOB_CANCEL = 0x4000,       /* 36 00 01: man overboard cancelled */
};

typedef enum {
    ST_DEC_OK = 0,       /* n values in v[] (n may be 0 when flags say why) */
    ST_DEC_UNKNOWN,      /* not a v1 datagram: raw callback only */
    ST_DEC_BAD_LENGTH,   /* known command, wrong length: drop and count */
} st_dec_status_t;

#define ST_DEC_MAX_VALUES 8

typedef struct {
    uint8_t n;
    st_value_t v[ST_DEC_MAX_VALUES];
    uint32_t flags;
} st_decoded_t;

/* Decode one complete, valid datagram (from st_link, ST_LINK_DATAGRAM only). */
st_dec_status_t st_codec_decode(const uint8_t *b, uint8_t len, st_decoded_t *out);

/* Value source for the encoder: returns false when the quantity has no
 * (fresh) value. The scheduler decides freshness; the codec only asks. */
typedef bool (*st_value_get_fn)(st_quantity_t q, double *value, void *arg);

/* Text source for the encoder (only ST_Q_WAYPOINT_NAME so far): false when
 * the quantity has no (fresh) text, else *text points at a NUL-terminated
 * UTF-8 string that stays valid during the st_codec_encode_ex() call. */
typedef bool (*st_text_get_fn)(st_quantity_t q, const char **text, void *arg);

/* Encode datagram 'cmd' into out (>= 18 bytes). Returns the length, or 0
 * when cmd can't be encoded or a required value is missing or not finite
 * (the slot then stays silent; never 0 on the display). Optional inputs: 9C rudder (0 when missing), bearing
 * and distance of 85 (see st_codec_encode_ex). 25 needs both
 * total and trip. Out-of-range values are clamped to what the field holds, except latitude and longitude
 * (50, 51: beyond 90 / 180 degrees), time (54: a negative unix time, or one past 1e11 s) and date (56: the same,
 * or a year outside 2000..2255), which are refused. */
uint8_t st_codec_encode(uint8_t cmd, st_value_get_fn get, void *arg, uint8_t *out);

/* The same, with a text source as well (get_text may be NULL: then 82 is
 * never encoded). arg goes to both. st_codec_encode() is this with NULL.
 *  85: the cross-track error is required (Knauf: F without it, as 2, 4 or
 *      6, causes data errors on the receivers); bearing and distance are
 *      optional: one that is missing or not finite clears its F bit and is
 *      sent as 0. Nothing is sent without a (finite) cross-track error. The bearing is the magnetic one when
 *      it is there, else the true one (U & 8). Cross-track error beyond
 *      40.95 nm is clamped (the sign stays); a distance is sent in 1/100 nm
 *      (Y & 1) below 10 nm (Knauf), in 1/10 nm from 10 nm up to 409.5 nm, and
 *      left out beyond that or when negative.
 *  82: the text through st_codec_name4(). */
uint8_t st_codec_encode_ex(uint8_t cmd, st_value_get_fn get, st_text_get_fn get_text, void *arg, uint8_t *out);

/* Lamp level (30) -> `30 00 0Y`, Y = level * 4 (0 = L0 off, 4 = L1, 8 = L2,
 * C = L3; Knauf rev. 3.23). The high nibble of byte 1 is 0, as in Knauf's
 * layout (the ST50 sends 7 there, docs/datagrams.md, lamp level). Returns 3, or 0 for
 * a level outside 0..3 or a NULL out. 30 is not sent periodically (its table
 * entry has can_encode false): this is a one-off command for
 * st_core_send_once_ex(). */
#define ST_CODEC_LAMP_MAX 3
uint8_t st_codec_encode_lamp(int level, uint8_t out[3]);

/* Autopilot keys (86), as the Z101 remote sends them: `86 11 YY yy`, YY the
 * key code and yy = 0xFF - YY (Knauf rev. 3.23; the same codes as the
 * signalk-autopilot plugin's raymarinest.js). Only these keys are ever sent;
 * Knauf's long presses, other combinations and hold-to-repeat codes are not.
 * Never renumber: the values are the bus codes. */
typedef enum {
    ST_AP_KEY_AUTO = 0x01,
    ST_AP_KEY_STANDBY = 0x02,
    ST_AP_KEY_TRACK = 0x03,
    ST_AP_KEY_MINUS_1 = 0x05,
    ST_AP_KEY_MINUS_10 = 0x06,
    ST_AP_KEY_PLUS_1 = 0x07,
    ST_AP_KEY_PLUS_10 = 0x08,
    ST_AP_KEY_TACK_PORT = 0x21,      /* -1 and -10 together */
    ST_AP_KEY_TACK_STARBOARD = 0x22, /* +1 and +10 together */
    ST_AP_KEY_WIND = 0x23,           /* Standby and Auto together */
} st_ap_key_t;

/* The remote's source nibble: X of `86 X1`. */
#define ST_CODEC_AP_KEY_SOURCE 1

/* True for a key in st_ap_key_t. */
bool st_codec_ap_key_valid(int key);
/* Short name ("auto", "-10", "tack_port" ...) of a key in st_ap_key_t, NULL
 * for any other code. */
const char *st_codec_ap_key_name(int key);
/* key -> `86 11 YY yy` with the check byte computed. Returns 4, or 0 for a
 * key outside st_ap_key_t or a NULL out. A one-off command for
 * st_core_send_once_opts(): never sent periodically and never retried. */
uint8_t st_codec_encode_ap_key(int key, uint8_t out[4]);
/* A received 86 -> its source nibble X and key code YY. False (outputs
 * untouched) for a wrong length (must be 4: `86 X1 YY yy`), another
 * command, or a check byte that is not 0xFF - YY. Any key code with a good
 * check byte is taken (also long presses and other sources' codes); see
 * st_codec_ap_key_valid() for the keys this bridge sends. */
bool st_codec_parse_ap_key(const uint8_t *b, uint8_t len, uint8_t *source, uint8_t *key);

/* Waypoint name -> the four characters of 82 (0x30..0x6F), NUL-terminated.
 * Leading and trailing spaces are dropped; a to z become A to Z; any other
 * character outside 0x30..0x6F becomes ST_CODEC_NAME_SUBST (a UTF-8 sequence
 * counts as one character, a stray continuation byte as none). Then the last
 * four characters are kept (as A2 does) and a shorter name is padded with
 * leading '0's, which the decoder strips again ("999" -> "0999").
 * False (out = "") for NULL or a name with no characters. */
#define ST_CODEC_NAME_SUBST '_'
bool st_codec_name4(const char *text, char out[5]);

/* Ordering between datagrams: after the text that cmd carries changes, the
 * datagram *lead must be sent first (82 after 85 on a waypoint change, per
 * Knauf). False when cmd has no such rule. */
bool st_codec_lead(uint8_t cmd, uint8_t *lead);

/* Most datagram types st_codec_table() may hold; every one gets a scheduler
 * slot. Checked when st_codec.c is compiled. */
#define ST_CODEC_MAX_TYPES 40
#define ST_DGRAM_MAX_Q ST_DEC_MAX_VALUES

/* Static description of a v1 datagram type. */
typedef struct {
    uint8_t cmd;
    uint8_t len;               /* total length in bytes; 0 = it varies and st_codec_decode() checks it
                                * itself (A5; never with can_encode). Anything that sizes a datagram
                                * from this must handle 0. */
    const char *name;          /* "depth", "wind_angle", ... (config key) */
    bool can_decode;
    bool can_encode;
    st_quantity_t q[ST_DGRAM_MAX_Q]; /* quantities it carries (ST_Q_NONE = unused) */
    uint32_t default_period_ms; /* spec 5.2 rule 6; 0 = not sent by default */
} st_dgram_info_t;

/* Info for cmd, or NULL when it isn't a v1 datagram. */
const st_dgram_info_t *st_codec_info(uint8_t cmd);

/* All v1 datagram types, for iterating (config UI, scheduler setup). */
const st_dgram_info_t *st_codec_table(uint8_t *count);

/* Short names for logs and adapters ("depth_below_transducer", ...). */
const char *st_quantity_name(st_quantity_t q);

#ifdef __cplusplus
}
#endif
