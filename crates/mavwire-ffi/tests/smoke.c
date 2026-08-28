/* Minimal C smoke test for the mavwire C FFI: links against
 * libmavwire_ffi and exercises the header end to end against real
 * captured v2 frames (the same fixtures verified in mavwire's own
 * tests). */

#include <stdio.h>
#include <string.h>

#include "mavwire.h"

static int failures = 0;

#define CHECK(cond)                                                          \
  do {                                                                       \
    if (!(cond)) {                                                           \
      fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);        \
      failures++;                                                            \
    }                                                                        \
  } while (0)

int main(void) {
  printf("mavwire version: %s\n", mavwire_version());

  /* real captured HEARTBEAT v2 frame: type=2 autopilot=3 base_mode=81
   * custom_mode=0 system_status=4 mavlink_version=3, sysid=1 compid=1
   * seq=0 */
  uint8_t hb_frame[] = {0xfd, 0x09, 0x00, 0x00, 0x00, 0x01, 0x01, 0x00,
                         0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x03,
                         0x51, 0x04, 0x03, 0xe7, 0x1e};
  MavwireError err = MAVWIRE_ERROR_OK;
  MavwireMessage *hb = mavwire_decode(hb_frame, sizeof(hb_frame), &err);
  CHECK(hb != NULL);
  CHECK(err == MAVWIRE_ERROR_OK);
  CHECK(mavwire_message_id(hb) == 0); /* HEARTBEAT */
  CHECK(mavwire_message_system_id(hb) == 1);
  CHECK(mavwire_message_component_id(hb) == 1);

  MavwireHeartbeat heartbeat;
  CHECK(mavwire_message_as_heartbeat(hb, &heartbeat));
  CHECK(heartbeat.mav_type == 2);
  CHECK(heartbeat.autopilot == 3);
  CHECK(heartbeat.base_mode == 81);
  CHECK(heartbeat.system_status == 4);
  CHECK(heartbeat.mavlink_version == 3);

  /* a non-matching accessor must fail cleanly on this handle */
  MavwireSysStatus sys_status;
  CHECK(!mavwire_message_as_sys_status(hb, &sys_status));

  mavwire_message_free(hb);

  /* real captured STATUSTEXT v2 frame (truncated payload, trailing zero
   * bytes stripped): severity=6 text="hello" id=0 chunk_seq=0 */
  uint8_t st_frame[] = {0xfd, 0x06, 0x00, 0x00, 0x00, 0x01, 0x01, 0xfd,
                         0x00, 0x00, 0x06, 0x68, 0x65, 0x6c, 0x6c, 0x6f,
                         0x47, 0x95};
  MavwireMessage *st = mavwire_decode(st_frame, sizeof(st_frame), &err);
  CHECK(st != NULL);
  CHECK(mavwire_message_id(st) == 253); /* STATUSTEXT */

  MavwireStatusText statustext;
  CHECK(mavwire_message_as_statustext(st, &statustext));
  CHECK(statustext.severity == 6);
  CHECK(strcmp(statustext.text, "hello") == 0);

  mavwire_message_free(st);

  /* NULL handling: decode errors must not crash, and accessors on NULL
   * must return their documented defaults rather than dereferencing
   * anything. */
  MavwireError bad_err = MAVWIRE_ERROR_OK;
  uint8_t garbage[] = {0x00, 0x01, 0x02};
  CHECK(mavwire_decode(garbage, sizeof(garbage), &bad_err) == NULL);
  CHECK(bad_err == MAVWIRE_ERROR_FRAME);

  CHECK(mavwire_decode(NULL, 0, &bad_err) == NULL);
  CHECK(bad_err == MAVWIRE_ERROR_NULL_INPUT);

  CHECK(mavwire_message_id(NULL) == 0xFFFFFFFFu);
  CHECK(mavwire_message_system_id(NULL) == 0);
  CHECK(!mavwire_message_as_heartbeat(NULL, &heartbeat));

  mavwire_message_free(NULL); /* must be a safe no-op */

  if (failures == 0) {
    printf("all checks passed\n");
    return 0;
  }
  fprintf(stderr, "%d check(s) failed\n", failures);
  return 1;
}
