/* The parser after a resync onto a frame that it already buffered. The link fuzzer
 * (stm32/tests/fuzz_link.cpp) found this case. A header with a long length in the noise makes the
 * parser buffer the real frame and the bytes after it. When that bogus frame fails, the real frame
 * comes out once. The frames after it also come out. */
#include <stdio.h>
#include <string.h>

#include "../link.h"
#include "../../test/check.h"

static void test_frame_after_bogus_length(void) {
  uint8_t a[LINK_FRAME_MAX], b[LINK_FRAME_MAX], stream[4 * LINK_FRAME_MAX];
  const uint8_t pl[] = {1, 2, 3};
  size_t na = link_build_request(8, LINK_OP_FAULT_RESET, NULL, 0, a);
  size_t nb = link_build_request(9, LINK_OP_PARAM_SET, pl, 3, b);
  size_t k = 0;
  /* The stream from the fuzzer: noise with a header that gives 0x35 bytes, then the frame. */
  const uint8_t noise[] = {0x7D, 0x00, 0x08, 0x7A, 0x35, 0xEF, 0x06, 0x8F, 0x21, 0x40, 0x00, 0x9F};
  memcpy(stream, noise, sizeof(noise));
  k += sizeof(noise);
  memcpy(stream + k, a, na);
  k += na;
  while (k < 3 + 0x35 + 2) /* filler until the bogus frame is complete (and fails) */
    stream[k++] = 0x55;
  memcpy(stream + k, b, nb);
  k += nb;

  link_parser p;
  link_parser_init(&p, LINK_REQUEST);
  int got_a = 0, got_b = 0, other = 0;
  for (size_t i = 0; i < k; i++) {
    if (!link_parser_feed(&p, stream[i]))
      continue;
    size_t n = link_frame_len(p.buf);
    if (n == na && memcmp(p.buf, a, na) == 0)
      got_a++;
    else if (n == nb && memcmp(p.buf, b, nb) == 0)
      got_b++;
    else
      other++;
  }
  CHECK(got_a == 1); /* comes out once, not once for each byte after it */
  CHECK(got_b == 1); /* and the next frame still comes out */
  CHECK(other == 0);
}

/* WDG-17: the first-install probe sends 0x7F at 8E1 three times. At 8N1 each reads as 0x7F (the
 * even-parity bit, 1, falls in the stop bit's place), with no framing error. Outside a frame the
 * parser drops it. Inside a frame cut by an ESP32 restart, the frame fails its CRC, and the next
 * frame still comes out. */
static void test_probe_bytes_dropped(void) {
  uint8_t a[LINK_FRAME_MAX], stream[3 * LINK_FRAME_MAX];
  size_t na = link_build_request(5, LINK_OP_FAULT_RESET, NULL, 0, a);
  for (int cut = 0; cut < 2; cut++) {
    size_t k = 0;
    if (cut) { /* the first half of a frame, then the restart */
      memcpy(stream, a, na / 2);
      k = na / 2;
    }
    for (int i = 0; i < 3; i++)
      stream[k++] = 0x7F;
    memcpy(stream + k, a, na);
    k += na;
    link_parser p;
    link_parser_init(&p, LINK_REQUEST);
    int got = 0, other = 0;
    for (size_t i = 0; i < k; i++) {
      if (!link_parser_feed(&p, stream[i]))
        continue;
      if (link_frame_len(p.buf) == na && memcmp(p.buf, a, na) == 0)
        got++;
      else
        other++;
    }
    CHECK(got == 1);
    CHECK(other == 0);
  }
}

int main(void) {
  test_frame_after_bogus_length();
  test_probe_bytes_dropped();
  return check_report("parser resync");
}
