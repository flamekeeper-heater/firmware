/* The Flamekeeper link between the ESP32 and the safety MCU (DESIGN.md): frames,
 * records and the MCU-side helpers. Plain C99 with no hardware access. Both firmware projects build
 * it: the ESP32 through symlinks in esp32/components/flamekeeper/, the STM32 directly. The tests in
 * tests/ run on the host.
 *
 * Time is a wrapping uint32_t millisecond count. Elapsed time is always (uint32_t)(now - then). */
#ifndef FLAMEKEEPER_LINK_H
#define FLAMEKEEPER_LINK_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LINK_MAJOR 1

/* ---------------------------------------------------------------- frames */

#define LINK_REQUEST 0x7A /* ESP32 -> MCU */
#define LINK_REPLY 0x7B   /* MCU -> ESP32 */
#define LINK_FRAME_MAX 64 /* whole frame, CRC included */
#define LINK_REQUEST_OVERHEAD 6 /* header, len, seq, op, CRC */
#define LINK_REPLY_OVERHEAD 7   /* the same plus the result byte */
#define LINK_REQUEST_PAYLOAD_MAX (LINK_FRAME_MAX - LINK_REQUEST_OVERHEAD)
#define LINK_REPLY_PAYLOAD_MAX (LINK_FRAME_MAX - LINK_REPLY_OVERHEAD)

enum {
  LINK_OP_HELLO = 0x01,
  LINK_OP_POLL = 0x02,
  LINK_OP_DETAIL = 0x03,
  LINK_OP_PARAM_DESCRIBE = 0x20,
  LINK_OP_PARAM_GET = 0x21,
  LINK_OP_PARAM_SET = 0x22,
  LINK_OP_PARAM_APPLY = 0x23,
  LINK_OP_PARAM_DISCARD = 0x24,
  LINK_OP_PARAM_DEFAULTS = 0x25,
  LINK_OP_PARAM_HELP = 0x26,
  LINK_OP_FAULT_RESET = 0x30,
  LINK_OP_GLOW_NEW_PLUG = 0x31, /* a new glow plug is fitted: clears the stored plug type check */
  LINK_OP_FAULT_LOG = 0x32,       /* the MCU's fault log, a page at a time, newest first */
  LINK_OP_FAULT_LOG_CLEAR = 0x33, /* empties the log ('C' 'L' as confirmation) */
  LINK_OP_SNAPSHOT = 0x34,        /* the inputs at the newest latched fault or failed self-test (LNK-13) */
  LINK_OP_CHECKUP = 0x35,         /* the check up's step and readings (CHK-5) */
  LINK_OP_LATCH_TEST = 0x36,      /* starts or reads the overheat latch's test (OVH-18) */
  LINK_OP_UPDATE_PREPARE = 0x40,
};

/* Result codes: the same as in the app protocol (PROTOCOL.md). */
enum {
  LINK_OK = 0x00,
  LINK_STORED = 0x01,
  LINK_UNKNOWN_OP = 0x10,
  LINK_BAD_LENGTH = 0x11,
  LINK_OUT_OF_RANGE = 0x12,
  LINK_NOT_SUPPORTED = 0x13,
  LINK_NOT_OFF = 0x20,
  LINK_BUSY = 0x22,
  LINK_REFUSED = 0x2F,
};

/* CRC16-Modbus (poly 0xA001 reflected, init 0xFFFF). */
uint16_t link_crc16(const uint8_t *data, size_t len);

/* Builds a frame into out (LINK_FRAME_MAX bytes). Returns its length, 0 if the payload is too long. */
size_t link_build_request(uint8_t seq, uint8_t op, const uint8_t *payload, size_t len, uint8_t *out);
size_t link_build_reply(uint8_t seq, uint8_t op, uint8_t result, const uint8_t *payload, size_t len,
                        uint8_t *out);

/* Byte-stream parser for one direction. It finds frames that start with `header` and have a
 * plausible length and a good CRC. It resynchronises after noise or a bad frame. */
typedef struct {
  uint8_t header;
  uint8_t buf[LINK_FRAME_MAX];
  uint8_t count;
  uint8_t handed; /* the length of the last frame given out, or 0; the next byte consumes it */
  uint32_t bad;   /* frames dropped because of a bad CRC or length */
} link_parser;

void link_parser_init(link_parser *p, uint8_t header);
/* Feeds one byte. Returns 1 when buf holds a complete valid frame (length link_frame_len(buf)). The
 * frame stays there until the next byte. */
int link_parser_feed(link_parser *p, uint8_t byte);

static inline size_t link_frame_len(const uint8_t *f) { return (size_t) f[1] + 2; }
static inline uint8_t link_frame_seq(const uint8_t *f) { return f[2]; }
static inline uint8_t link_frame_op(const uint8_t *f) { return f[3]; }
/* Requests: payload after op. Replies: result after op, then payload. */
static inline const uint8_t *link_request_payload(const uint8_t *f) { return f + 4; }
static inline size_t link_request_payload_len(const uint8_t *f) { return (size_t) f[1] - 4; }
static inline uint8_t link_reply_result(const uint8_t *f) { return f[4]; }
static inline const uint8_t *link_reply_payload(const uint8_t *f) { return f + 5; }
static inline size_t link_reply_payload_len(const uint8_t *f) { return (size_t) f[1] - 5; }

/* ---------------------------------------------------------------- records */

/* Little-endian fields, as every record lays them out. */
static inline void link_put16(uint8_t *p, uint16_t v) {
  p[0] = (uint8_t) v;
  p[1] = (uint8_t) (v >> 8);
}
static inline void link_put32(uint8_t *p, uint32_t v) {
  for (int i = 0; i < 4; i++)
    p[i] = (uint8_t) (v >> (8 * i));
}
static inline uint16_t link_get16(const uint8_t *p) { return (uint16_t) (p[0] | ((uint16_t) p[1] << 8)); }
static inline uint32_t link_get32(const uint8_t *p) {
  return (uint32_t) p[0] | ((uint32_t) p[1] << 8) | ((uint32_t) p[2] << 16) | ((uint32_t) p[3] << 24);
}

/* Unknown values (as in the app protocol). */
#define LINK_UNKNOWN_I8 ((int8_t) -128)
#define LINK_UNKNOWN_I16 ((int16_t) 0x8000)
#define LINK_UNKNOWN_U16 0xFFFFu
#define LINK_UNKNOWN_U8 0xFFu
#define LINK_UNKNOWN_U32 0xFFFFFFFFu

/* Capability bits (Info). */
#define LINK_CAP_FAN_ONLY (1u << 0)
#define LINK_CAP_PRIME (1u << 1)
#define LINK_CAP_PRIME_STOP (1u << 2)
#define LINK_CAP_PARAMETERS (1u << 3)
#define LINK_CAP_LATCH_TEST (1u << 4)  /* LATCH_TEST */
/* Bits 5-14: unused. */
#define LINK_CAP_FAULT_LOG (1u << 15)  /* FAULT_LOG and FAULT_LOG_CLEAR; Status log_seq */

enum { LINK_KIND_STM32 = 2 };
enum {
  LINK_RESET_UNKNOWN = 0,
  LINK_RESET_POWER_ON = 1,
  LINK_RESET_WATCHDOG = 2,
  LINK_RESET_PIN = 3,
  LINK_RESET_BROWN_OUT = 4,
  LINK_RESET_BOOTLOADER = 5,
  LINK_RESET_SOFTWARE = 6,
};
#define LINK_CHECK_OPTION_BYTES (1u << 0)
#define LINK_CHECK_SELF_TEST (1u << 1)
#define LINK_CHECK_NTC_OPEN (1u << 2)
/* The saved heater parameters were missing, unreadable or refused at the last reset: the table's
 * defaults (or some of them) run. It clears with the next apply that saves. Starts stay allowed. */
#define LINK_CHECK_PARAMS_DEFAULT (1u << 3)

#define LINK_TEXT_MAX 32
typedef struct {
  uint8_t major, kind;
  uint8_t version[3];
  uint32_t capabilities;
  uint8_t param_count;
  uint8_t reset_reason;
  uint8_t checks;
  uint16_t self_test_failed;  /* the power-up test's failed checks (CHECK_FAIL_*, stm32/core/checks.h) */
  uint16_t self_test_peak_ma; /* the peak pump current of its last test pulse, mA */
  char text[LINK_TEXT_MAX + 1];
} link_info;

enum { LINK_MODE_OFF = 0, LINK_MODE_HEAT = 1, LINK_MODE_FAN = 2, LINK_MODE_PRIME = 3, LINK_MODE_CHECKUP = 4 };
#define LINK_WANT_UPDATING (1u << 1) /* a board firmware update holds starts: the MCU refuses them */

typedef struct {
  uint8_t start;   /* start number */
  uint8_t mode;    /* LINK_MODE_* */
  uint8_t power;   /* 0..100 % */
  int8_t fuel_trim; /* % */
  int16_t fan_trim; /* %, -30..30 */
  uint8_t flags;   /* LINK_WANT_* */
} link_desired;
#define LINK_DESIRED_SIZE 7

/* Heater states and faults: the app protocol's codes. */
#define LINK_STATUS_FAULT_LATCHED (1u << 0)
#define LINK_STATUS_SUPPLY_PRESENT (1u << 1)
#define LINK_STATUS_OVERHEAT_TRIPPED (1u << 2)
#define LINK_STATUS_DEADMAN_STOP (1u << 3)
#define LINK_STATUS_PARAMS_STAGED (1u << 4)
#define LINK_STATUS_NO_STARTS (1u << 5)
#define LINK_STATUS_PLUG_WARNING (1u << 6) /* this run started with a glow-plug-type warning */

typedef struct {
  uint8_t state, detail, fault, fault_detail, flags;
  uint8_t start_ack, start_result;
  uint8_t power;          /* the running power, 1..100 %; 0: nothing on the power line */
  int16_t heat_exchanger; /* 0.1 C */
  uint16_t supply;        /* 0.01 V */
  uint16_t fan_rpm;
  uint16_t pump;          /* 0.01 Hz */
  uint16_t glow_w;
  uint16_t prime_left_s;
  uint32_t run_time_s;    /* lifetime */
  uint8_t log_seq;        /* the seq of the newest fault log entry, 0 when the log is empty */
  uint8_t power_reason;   /* why the running power is, or is not, the target power: the app protocol's code */
  uint8_t overheat_trim;  /* OVH-15: the share of the pump rate a hot heat exchanger takes off, as applied, % */
  int8_t fuel_trim;       /* PMP-20: the board's fuel trim as the pump gets it, % */
} link_status;
#define LINK_STATUS_SIZE 28

typedef struct {
  int16_t board, ts_fan, ts_glow; /* 0.1 C */
  uint16_t glow_v, glow_a, fan_v, fan_a; /* 0.01 V / A; glow: inside the plug's pulse */
  uint16_t pump_ma, co_ppm, vdda_mv;
  uint8_t co_state; /* the CO sensor state of the app protocol (0 not fitted .. 6 too cold) */
  uint16_t hall_edges; /* the fan's Hall edges since the MCU's power-up, wrapping */
  uint8_t pump_fault;  /* the pump stage's fault (PUMP_FAULT_*: 1 overcurrent, 2 low side, 3 open coil,
                          4 high side), 0 none; kept until a fault reset */
  uint16_t pump_end_ma, pump_mid_ma, pump_decay_ma; /* the last stroke's peak, then the current half
                          the decay time and the decay time after it (PMP-8), mA */
  uint16_t fan_target; /* the fan speed the sequencer asks for, rpm (0: off) */
  uint16_t pump_low_strokes; /* PMP-15: full strokes with no current rise since the MCU's power-up, wrapping */
  uint16_t pump_low_v; /* the pump's + wire in the last of them (its lowest reading), 0.01 V */
  uint16_t glow_w;     /* GLW-2: the power the plug took, the mean of the last second, W */
  uint8_t co_check_try;    /* CO-4: the last heater check try that ended: 0 none, 1 first, 2 second */
  uint8_t co_check_passed;
  uint16_t co_check_before, co_check_after; /* the CO ADC reading before it and at its end */
  int16_t co_check_board;  /* the board temperature at its start, 0.1 C */
  uint16_t co_check_recover; /* the CO ADC reading 30 s after the heater came back on (unknown until then) */
} link_detail;
#define LINK_DETAIL_SIZE 48

#define LINK_PARAM_NAME_MAX 24
typedef struct {
  uint8_t index, count;
  uint16_t id;
  uint8_t flags, unit, decimals;
  int32_t min, max, step;
  uint8_t group; /* the parameter group of the app protocol (PROTOCOL.md) */
  uint8_t level; /* 0 basic, 1 advanced, 2 expert */
  int32_t def;   /* the default value; valid with LINK_PARAM_HAS_DEFAULT in flags */
  char name[LINK_PARAM_NAME_MAX + 1];
} link_param_desc;
#define LINK_PARAM_DESC_FIXED 25
/* Descriptor flags: the app protocol's parameter flags (PROTOCOL.md). Bit 3: def is known. */
#define LINK_PARAM_HAS_DEFAULT (1u << 3)

/* PARAM_HELP: the description of a parameter, in pieces (DESIGN.md). */
#define LINK_PARAM_HELP_MAX 120
#define LINK_PARAM_HELP_FIXED 4 /* id, offset, total length */
#define LINK_PARAM_HELP_CHUNK (LINK_REPLY_PAYLOAD_MAX - LINK_PARAM_HELP_FIXED)

#define LINK_PARAM_KNOWN (1u << 0)
#define LINK_PARAM_STAGED (1u << 1)
typedef struct {
  uint16_t id;
  uint8_t flags;
  int32_t value, staged;
} link_param_value;
#define LINK_PARAM_VALUE_SIZE 11

/* FAULT_LOG: one entry of the MCU fault log (DESIGN.md). A fault entry is a run or a start that
 * ended with a fault, or a stop for a reason that is not a fault (code 0: the dead-man). A reset
 * entry is an MCU reset that is not a plain power-up. */
enum { LINK_LOG_FAULT = 1, LINK_LOG_RESET = 2 };
typedef struct {
  uint8_t kind;      /* LINK_LOG_* */
  uint8_t code;      /* FAULT: the fault (link_status.fault); RESET: the reason, LINK_RESET_* */
  uint8_t why;       /* FAULT: why it stopped (link_status.fault_detail); RESET: 0 */
  uint8_t step;      /* FAULT: the sequencer step at the fault; RESET: the step after it (link_status.detail) */
  uint8_t seq;       /* 1-255, one more for each entry, wrapping past 0 */
  int8_t board_c;    /* the board temperature at that time, whole C, or LINK_UNKNOWN_I8 */
  int16_t hx;        /* the heat exchanger at that time, 0.1 C */
  uint16_t supply;   /* the supply at that time, 0.01 V */
  uint32_t uptime_s; /* seconds after the last MCU reset */
} link_fault_entry;
#define LINK_FAULT_ENTRY_SIZE 14
#define LINK_FAULT_LOG_PAGE 4 /* entries in one FAULT_LOG reply, after the entry count of the log */

/* SNAPSHOT (LNK-13): the safety MCU's inputs in the millisecond a fault latched or a self-test
 * failed. Request: u8 which (LINK_SNAPSHOT_RUN or LINK_SNAPSHOT_TEST). Reply: the record, or
 * LINK_OUT_OF_RANGE while there is none. The counts are raw, of VDDA. */
enum { LINK_SNAPSHOT_RUN = 0, LINK_SNAPSHOT_TEST = 1 };
enum { LINK_SNAP_RUN_FAULT = 1, LINK_SNAP_POWER_UP = 2, LINK_SNAP_PRE_START = 3 };
#define LINK_SNAP_ADC 10 /* GLOW_V, GLOW_I, PUMP_V, FAN_I, PUMP_I, NTC, BOARD, VIN, VREFINT, CO */
#define LINK_SNAP_OVERHEAT_N (1u << 0)
#define LINK_SNAP_PUMP_HS_FLT_N (1u << 1)
#define LINK_SNAP_HB_SHIFT 2 /* bits 2-3: the heartbeat asked, 0 stopped, 1 static high, 2 static low, 3 running */
#define LINK_SNAP_PUMP_CMD (1u << 4)
#define LINK_SNAP_GLOW_EN (1u << 5)
#define LINK_SNAP_LATCH_RESET (1u << 6)
#define LINK_SNAP_CO_HEATER (1u << 7)
typedef struct {
  uint8_t kind;         /* LINK_SNAP_* */
  uint8_t code;         /* run fault: link_status.fault; test: 0 */
  uint8_t why;          /* run fault: link_status.fault_detail; test: 0 */
  uint8_t step;         /* run fault: the sequencer step; test: the stage that failed */
  uint16_t failed;      /* run fault: the pump stage's fault; test: the failed checks */
  uint8_t log_seq;      /* run fault: its fault log entry; test: 0 */
  uint8_t lines;        /* LINK_SNAP_* line bits */
  uint32_t uptime_ms;   /* since the MCU reset */
  uint16_t hb_ms;       /* the time the heartbeat ran without a break */
  uint16_t adc[LINK_SNAP_ADC];
  uint16_t pump_peak_ma; /* the stroke in progress, or the test pulse */
  uint16_t hx_x16;      /* the heat exchanger's 1 s mean, 1/16 count */
  uint16_t vin;         /* the supply's mean, counts */
  uint16_t stroke_ma, decay_ma; /* the last full stroke's peak and the current 30 ms after it */
  uint16_t low_strokes; /* PMP-15 */
  uint16_t fan_rpm, fan_target;
  uint16_t step_s;      /* run fault: the time in that step; test: 0 */
  uint16_t vdda_mv;
} link_snapshot;
#define LINK_SNAPSHOT_SIZE 54

/* CHECKUP (CHK-5): the last check up since the MCU reset, read at any time. Request: no bytes. The
 * board judges the readings. Unknown readings: LINK_UNKNOWN_U16, LINK_UNKNOWN_I16. */
enum {
  LINK_CHECKUP_NONE = 0,
  LINK_CHECKUP_SELF_TEST = 1,
  LINK_CHECKUP_FAN = 2,   /* the fan spins up */
  LINK_CHECKUP_GLOW = 3,
  LINK_CHECKUP_SWEEP = 4, /* Fan min, the ramp, Fan max */
  LINK_CHECKUP_PUMP = 5,
  LINK_CHECKUP_PURGE = 6,
  LINK_CHECKUP_DONE = 7,
  LINK_CHECKUP_ENDED = 8, /* a stop or a fault ended it: fault and why as Status gave them, 0 0 for a stop */
};
typedef struct {
  uint8_t step;           /* LINK_CHECKUP_* */
  uint8_t fault, why;     /* with LINK_CHECKUP_ENDED */
  uint8_t plug_type;      /* the type the plug check found from the resistance: 12, 24, or 0 */
  uint8_t plug_verdict;   /* the plug check (PLUG_GO, PLUG_WARN, PLUG_REFUSE_*), 0xFF not judged */
  uint8_t strokes;        /* the pump strokes in the pump step */
  uint8_t at;             /* the step it runs, or the step it was in at the end (LINK_CHECKUP_SELF_TEST..PURGE) */
  uint16_t self_test_failed; /* CHECK_FAIL_* of its pre-start test */
  uint16_t fan_min_target, fan_min_rpm; /* the hold at Fan min: the speed asked, the mean measured */
  uint16_t fan_max_target, fan_max_rpm; /* ... at Fan max */
  uint16_t fan_max_ca;    /* the fan current at Fan max, 0.01 A */
  uint16_t plug_mohm;     /* the probe's resistance */
  uint16_t glow_cv, glow_ca; /* the plug's voltage and current in the last pulse of the glow step */
  uint16_t stroke_ma;     /* the stroke's peak current */
  uint16_t rise_ma;       /* PMP-15: the peak a stroke must reach */
  uint16_t supply_min_cv; /* the lowest supply during the check up */
  int16_t hx_c10, board_c10; /* the heat exchanger and the board at the start, 0.1 C */
} link_checkup;
#define LINK_CHECKUP_SIZE 36

/* LATCH_TEST (OVH-18): the test of the overheat latch, with a person who closes and opens the
 * heat-exchanger sensor's two pins. Request: no bytes to read it, or 'L' 'T' to start it. The reply
 * is the record of the last one since the MCU reset; a refused start has none. */
enum {
  LINK_LATCH_NONE = 0,
  LINK_LATCH_ARMED = 1,    /* the pump with the latch armed */
  LINK_LATCH_CLOSE = 2,    /* waits until the pins are closed */
  LINK_LATCH_TRIPPED = 3,  /* the pump with the latch tripped */
  LINK_LATCH_OPEN = 4,     /* waits until the pins are open */
  LINK_LATCH_POWER_UP = 5, /* the full power-up test */
  LINK_LATCH_PASSED = 6,
  LINK_LATCH_FAILED = 7,   /* starts stay refused until a pass or an MCU reset */
};
/* PMP-12 since the MCU reset: the tripped latch holds the pump off. */
enum { LINK_HOLD_NOT_RUN = 0, LINK_HOLD_RAN = 1, LINK_HOLD_SKIPPED = 2 /* the latch read armed */ };
typedef struct {
  uint8_t step;            /* LINK_LATCH_* */
  uint8_t at;              /* the step it runs, or the step it ended in (ARMED..POWER_UP) */
  uint8_t hold;            /* LINK_HOLD_* */
  uint16_t failed;         /* CHECK_FAIL_* */
  uint16_t armed_ma, armed_cv;     /* latch armed, heartbeat on: the pulse's peak, the pump's + wire */
  uint16_t stopped_cv;             /* heartbeat stopped: the + wire */
  uint16_t tripped_ma, tripped_cv; /* latch tripped, heartbeat on */
} link_latch_test;
#define LINK_LATCH_TEST_SIZE 16

/* encode: returns the length written into out (at least the record size). decode: returns 1 when
 * len is long enough. Decode ignores extra bytes at the end: a later minor version can add fields. */
size_t link_encode_info(const link_info *in, uint8_t *out);
int link_decode_info(const uint8_t *in, size_t len, link_info *out);
size_t link_encode_desired(const link_desired *in, uint8_t *out);
int link_decode_desired(const uint8_t *in, size_t len, link_desired *out);
size_t link_encode_status(const link_status *in, uint8_t *out);
int link_decode_status(const uint8_t *in, size_t len, link_status *out);
size_t link_encode_detail(const link_detail *in, uint8_t *out);
int link_decode_detail(const uint8_t *in, size_t len, link_detail *out);
size_t link_encode_param_desc(const link_param_desc *in, uint8_t *out);
int link_decode_param_desc(const uint8_t *in, size_t len, link_param_desc *out);
size_t link_encode_param_value(const link_param_value *in, uint8_t *out);
int link_decode_param_value(const uint8_t *in, size_t len, link_param_value *out);
size_t link_encode_fault_entry(const link_fault_entry *in, uint8_t *out);
int link_decode_fault_entry(const uint8_t *in, size_t len, link_fault_entry *out);
size_t link_encode_snapshot(const link_snapshot *in, uint8_t *out);
int link_decode_snapshot(const uint8_t *in, size_t len, link_snapshot *out);
size_t link_encode_checkup(const link_checkup *in, uint8_t *out);
int link_decode_checkup(const uint8_t *in, size_t len, link_checkup *out);
size_t link_encode_latch_test(const link_latch_test *in, uint8_t *out);
int link_decode_latch_test(const uint8_t *in, size_t len, link_latch_test *out);

/* Sets every field to unknown or zero, as an MCU fills them before it knows a value. */
void link_status_unknown(link_status *s);
void link_detail_unknown(link_detail *d);

/* ---------------------------------------------------------------- MCU side */

/* The functions that an MCU implementation gives. link_server_handle() decodes requests and calls
 * them. A function with an int return gives a result code (LINK_OK ...). */
typedef struct {
  void *ctx;
  void (*info)(void *ctx, link_info *out);
  void (*poll)(void *ctx, const link_desired *want, link_status *out);
  void (*detail)(void *ctx, link_detail *out);
  int (*param_describe)(void *ctx, uint8_t index, link_param_desc *out);
  int (*param_get)(void *ctx, uint16_t id, link_param_value *out);
  int (*param_set)(void *ctx, uint16_t id, int32_t value);
  int (*param_apply)(void *ctx, uint8_t save);
  int (*param_discard)(void *ctx);
  int (*param_defaults)(void *ctx);
  /* *text: the description (static storage, NUL-terminated). The server sends at most
   * LINK_PARAM_HELP_MAX bytes. "" when there is no description. */
  int (*param_help)(void *ctx, uint16_t id, const char **text);
  int (*fault_reset)(void *ctx);
  int (*glow_new_plug)(void *ctx);
  int (*update_prepare)(void *ctx, uint8_t *method);
  /* FAULT_LOG: writes up to LINK_FAULT_LOG_PAGE entries into out, from the `from`th newest (0: the
   * newest) towards the oldest. Returns the count. *total gives the number of entries in the log. */
  uint8_t (*fault_log)(void *ctx, uint8_t from, link_fault_entry *out, uint8_t *total);
  int (*fault_log_clear)(void *ctx);
  /* SNAPSHOT: LINK_OK with *out filled, or LINK_OUT_OF_RANGE when that slot is empty. */
  int (*snapshot)(void *ctx, uint8_t which, link_snapshot *out);
  void (*checkup)(void *ctx, link_checkup *out);
  /* LATCH_TEST: starts it when start is set, and fills *out in all cases. */
  int (*latch_test)(void *ctx, int start, link_latch_test *out);
  /* The server keeps here the link major of the ESP32 from its last HELLO (0 = no HELLO yet). When
   * this is set, the server refuses POLL with LINK_NOT_SUPPORTED until a HELLO of this major
   * (DESIGN.md). NULL = no check. */
  uint8_t *client_major;
} link_mcu;

/* Takes one complete, CRC-checked request (from link_parser) and writes the reply frame
 * (LINK_FRAME_MAX bytes). Returns the reply length. A null callback answers LINK_NOT_SUPPORTED. */
size_t link_server_handle(const link_mcu *mcu, const uint8_t *request, uint8_t *reply);

/* The start-number rule (DESIGN.md). */
typedef struct {
  uint8_t last;
  uint8_t seen; /* 0 until the first poll after a reset */
} link_start_gate;

void link_start_gate_init(link_start_gate *g);
/* Call with every poll. Returns 1 when this poll asks for a new start: a number that is not the
 * last used number, and a mode that is not off. The number is then used, whatever the MCU decides.
 * Thus the same number does not try a refused start again. The first poll after a reset only
 * records its number. */
int link_start_gate_check(link_start_gate *g, uint8_t start, uint8_t mode);

/* The dead-man (DESIGN.md). */
#define LINK_DEADMAN_MS 2000u
typedef struct {
  uint32_t last_ms;
  uint8_t heard;
} link_deadman;

static inline void link_deadman_init(link_deadman *d) { d->last_ms = 0, d->heard = 0; }
/* Call with each POLL that the MCU accepts. Other requests do not count: HELLO comes also from a
 * client whose link is down. */
static inline void link_deadman_feed(link_deadman *d, uint32_t now) { d->last_ms = now, d->heard = 1; }
/* Returns 1 when the link is silent for LINK_DEADMAN_MS (or never spoke) and the heater burns.
 * Then the MCU must burn off and cool down on its own. A frame fed after the read of `now` counts
 * as just heard (not as wrapped-around silence). */
int link_deadman_expired(const link_deadman *d, uint32_t now, int burning);

/* A supply above this is a 24 V system; a 12 V system stays below 15 V (both chips, GLW-10). */
#define LINK_SUPPLY_24V_ABOVE_CV 1800u

/* The fuel trim and the fan trim: at most this %, either way (both chips). */
#define LINK_TRIM_MAX_PCT 30

#ifdef __cplusplus
}
#endif

#endif /* FLAMEKEEPER_LINK_H */
