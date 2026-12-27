/* Rack Link: a normal 24 PPQN clock whose pulse widths carry the instrument's state (system/link.md).
 *
 * A frame is 48 pulses (two beats), one bit a pulse, short = 0 and long = 1:
 *   111111 0 | 6 x (5 bits, then a 0) | 01010
 * The 30 bits are version 2, root 4, scale 4, degree 3, scene 4, run 1, CRC 12, high bits first. The zeros
 * keep six 1s in a row out of the data, so the start of a frame can't be mistaken. The closing 01010 gives away a
 * lost or extra pulse before the state is used.
 * A user scale (8 and up) also needs its notes. They go in a frame of their own, version 1: version 2, scale 4, notes 12,
 * CRC 12. While such a scale is set the two frames take turns, the notes first. A receiver from before version 1
 * leaves those frames out and stays locked: it hears a good frame every four beats.
 * All receivers take a new state at the same moment: the first pulse of the next frame, which the sender puts on
 * a beat. Plain C, no allocation, no libraries. */
#ifndef RACKLINK_H_
#define RACKLINK_H_
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define RL_VERSION 0
#define RL_VERSION_NOTES 1
#define RL_USER_SCALE 8          /* the first scale whose notes are sent */
#define RL_FRAME 48              /* pulses */
#define RL_SHORT_MS 2
#define RL_LONG_MS 6
#define RL_THRESHOLD_MS 4        /* a pulse this long or longer is a 1 */

typedef struct {
  uint8_t root;                  /* 0-11, C = 0 */
  uint8_t scale;                 /* 0-15 */
  uint8_t degree;                /* 0-7 */
  uint8_t scene;                 /* 0-15 */
  uint8_t run;                   /* 0 or 1 */
  uint8_t notes_scale;           /* receiver: the scale that |notes| belongs to */
  uint16_t notes;                /* a user scale's notes, bit 0 = C (not the root) */
} rl_state;

typedef struct { uint32_t hi; uint32_t lo; uint8_t pos, notes; } rl_tx;             /* zero it to start */
typedef struct { uint32_t bits; uint8_t ones, count, wait, notes; rl_state next; } rl_rx;  /* zero it to start */

/* Sender. Call once a pulse: the bit to send. *s is read at the first pulse of each frame. */
int rl_tx_next(rl_tx *t, const rl_state *s);

/* Receiver. Call rl_rx_rise() at each rising edge: 1 when a state takes effect, now in *out; 2 when only
 * out->notes and out->notes_scale do (the rest is as it was: not known yet if no 1 came before).
 * Call rl_rx_fall() at each falling edge with the bit (pulse width >= the threshold).
 * If no pulse comes for a while, zero the rl_rx and keep the last state. */
int rl_rx_rise(rl_rx *r, rl_state *out);
void rl_rx_fall(rl_rx *r, int bit);

#ifdef __cplusplus
}
#endif
#endif
