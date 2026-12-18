/* The glow plug type (DESIGN.md, GLW-10 to GLW-13). There is no setting: the check finds the type
 * from the resistance that the first glow probe measures (R = supply / probe current), before a
 * start can heat the plug. Plain C99. Host-tested in ../tests/test_plug.c.
 *
 * - Cold plug (no glow for cold_ms, counted from 0 after any reset, and the heat exchanger near the
 *   board's temperature or below cold_hx_c10): under r12_max is a 12 V plug, r24_min..r24_max a
 *   24 V plug, any other value no start ("glow plug not recognised"). The check records the type
 *   in a record that the hardware layer keeps in flash.
 * - Warm plug: checked against the recorded type. A 12 V plug that reads above r12_warm_max, or a
 *   24 V plug below r24_warm_min, does not fit it. With no recorded type, a reading below r24_min
 *   is a 12 V plug on any supply (no 24 V plug reads that low): the check records it. Any other
 *   reading with no recorded type, or no fit: no start on a 24 V supply, a warning on a 12 V supply.
 * - A 24 V plug on a 12 V supply heats less: a warning. A plug outside every range never starts.
 *
 * Every figure is PROVISIONAL until the first boards measure real plugs. */
#ifndef FLAMEKEEPER_PLUG_H
#define FLAMEKEEPER_PLUG_H

#include <stddef.h>
#include <stdint.h>

#include "../../common/link/link.h"
#include "util.h"

#define PLUG_R12_MAX_MOHM 800u  /* GLW-10: a cold plug below this is a 12 V plug */
#define PLUG_R24_MIN_MOHM 1100u /* GLW-10: ... from this up, a 24 V plug */
typedef char plug_types_apart[(PLUG_R12_MAX_MOHM < PLUG_R24_MIN_MOHM) ? 1 : -1];

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint16_t r12_max_mohm;        /* GLW-10: under 0.8 Ohm cold: a 12 V plug */
  uint16_t r24_min_mohm, r24_max_mohm; /* 1.1-2.6 Ohm cold: a 24 V plug */
  uint16_t r12_warm_max_mohm;   /* GLW-12: a remembered 12 V plug above 1.4 Ohm: refused */
  uint16_t r24_warm_min_mohm;   /* ... a remembered 24 V plug below 1.3 Ohm: refused */
  uint32_t cold_ms;             /* GLW-11: no glow for 10 minutes */
  int16_t cold_hx_c10;          /* ... and the heat exchanger below 40 C */
  int16_t cold_near_c10;        /* ... or within 10 K of the board */
  uint16_t supply_24v_cv;       /* above this the supply counts as 24 V */
} plug_params;

void plug_params_default(plug_params *p);

enum {
  PLUG_GO = 0,
  PLUG_WARN = 1,            /* a start with a warning (GLW-13) */
  PLUG_REFUSE_RANGE = 2,    /* not recognised: outside every range (open, shorted, between the types) */
  PLUG_REFUSE_UNVERIFIED = 4, /* warm, 24 V supply: no recorded type (GLW-11) */
  PLUG_REFUSE_SANITY = 5,   /* warm, 24 V supply: the reading does not fit the recorded type (GLW-12) */
};

typedef struct {
  uint8_t verified_v;       /* the type that a cold start found, 12 or 24; 0: none */
} plug_record;

typedef struct {
  plug_params p;
  plug_record rec;
  uint8_t save_pending;     /* rec changed: the hardware layer writes plug_pack to flash */
  uint32_t since_ms;        /* glow last seen, or the reset: the cold time counts from here */
  uint8_t last_cold;        /* the current start's plug counts as cold (plug_begin) */
} plug;

void plug_init(plug *pl, const plug_params *p, uint32_t now_ms);
/* Glow went out to the plug: the cold time starts again. */
void plug_glow_seen(plug *pl, uint32_t now_ms);
/* "New glow plug installed": the recorded type is not valid for the new plug. */
void plug_new_plug(plug *pl);

/* A start begins: decides now, before any glow, whether the plug is cold. */
void plug_begin(plug *pl, uint32_t now_ms, int16_t hx_c10, int16_t board_c10);
/* The verdict for that start, from its first probe. */
uint8_t plug_judge(plug *pl, uint16_t vin_cv, uint16_t probe_ca);

/* A probe's resistance (the supply over its current), mOhm: 0xFFFF for no current, or above. */
uint16_t plug_r_mohm(uint16_t vin_cv, uint16_t probe_ca);
/* The type a cold resistance says: 12, 24, or 0 (outside both ranges). */
uint8_t plug_type_of(const plug_params *p, uint16_t r_mohm);

/* The flash record: magic, version, the verified type, CRC16. */
#define PLUG_IMAGE_SIZE 6u
size_t plug_pack(const plug *pl, uint8_t *out, size_t cap);
int plug_unpack(plug *pl, const uint8_t *in, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* FLAMEKEEPER_PLUG_H */
