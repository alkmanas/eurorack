#include "racklink.h"

static uint32_t crc12(uint32_t v)            /* of 18 bits, polynomial 0x80F */
{
  uint32_t c = 0xFFF;
  int i;
  for (i = 17; i >= 0; --i) {
    uint32_t top = ((c >> 11) ^ (v >> i)) & 1;
    c = (c << 1) & 0xFFF;
    if (top) c ^= 0x80F;
  }
  return c;
}

int rl_tx_next(rl_tx *t, const rl_state *s)
{
  int i, bit;
  if (t->pos == 0) {
    uint32_t v = ((uint32_t)RL_VERSION << 16) | ((uint32_t)(s->root & 15) << 12) | ((uint32_t)(s->scale & 15) << 8) |
                 ((uint32_t)(s->degree & 7) << 5) | ((uint32_t)(s->scene & 15) << 1) | (s->run & 1);
    t->notes = s->scale >= RL_USER_SCALE && !t->notes;
    if (t->notes) v = ((uint32_t)RL_VERSION_NOTES << 16) | ((uint32_t)(s->scale & 15) << 12) | (s->notes & 0xFFF);
    v = (v << 12) | crc12(v);
    t->hi = 0x7E;                            /* the first 25 bits: start, groups 1-3 */
    t->lo = 0;                               /* the last 23: groups 4-6, 01010 */
    for (i = 0; i < 3; ++i) t->hi = (t->hi << 6) | (((v >> (25 - 5 * i)) & 31) << 1);
    for (i = 3; i < 6; ++i) t->lo = (t->lo << 6) | (((v >> (25 - 5 * i)) & 31) << 1);
    t->lo = (t->lo << 5) | 10;               /* 01010 */
  }
  bit = t->pos < 25 ? (int)(t->hi >> (24 - t->pos)) & 1 : (int)(t->lo >> (47 - t->pos)) & 1;
  if (++t->pos == RL_FRAME) t->pos = 0;
  return bit;
}

int rl_rx_rise(rl_rx *r, rl_state *out)
{
  if (r->wait && --r->wait == 0) {
    if (!r->notes) {
      r->next.notes = out->notes;
      r->next.notes_scale = out->notes_scale;
      *out = r->next;
      return 1;
    }
    out->notes = r->next.notes;
    out->notes_scale = r->next.notes_scale;
    return 2;
  }
  return 0;
}

void rl_rx_fall(rl_rx *r, int bit)
{
  if (bit) {
    if (r->ones < 7) ++r->ones;
  } else {
    int start = r->ones >= 6;                 /* 7 when the 0 before them was lost or misread */
    r->ones = 0;
    if (start) {                             /* 111111 0: data begins at the next pulse */
      r->count = 1;
      r->bits = 0;
      r->wait = 0;
      return;
    }
  }
  if (r->wait) {                             /* the closing 01010: anything else means a pulse was lost or added */
    if ((bit != 0) != !(r->wait & 1)) r->wait = 0;
    return;
  }
  if (!r->count) return;
  if (r->count % 6 == 0) {                   /* the 0 after each five bits */
    if (bit) { r->count = 0; return; }
  } else {
    r->bits = (r->bits << 1) | (uint32_t)(bit != 0);
  }
  if (++r->count > 36) {
    uint32_t v = r->bits >> 12;
    r->count = 0;
    if ((r->bits & 0xFFF) != crc12(v)) return;
    r->notes = (v >> 16) == RL_VERSION_NOTES;
    if (r->notes) {
      r->next.notes = (uint16_t)(v & 0xFFF);
      r->next.notes_scale = (uint8_t)((v >> 12) & 15);
      r->wait = 6;
      return;
    }
    if ((v >> 16) != RL_VERSION || ((v >> 12) & 15) > 11) return;
    r->next.root = (uint8_t)((v >> 12) & 15);
    r->next.scale = (uint8_t)((v >> 8) & 15);
    r->next.degree = (uint8_t)((v >> 5) & 7);
    r->next.scene = (uint8_t)((v >> 1) & 15);
    r->next.run = (uint8_t)(v & 1);
    r->wait = 6;                             /* the closing 01010, then the next frame's first pulse */
  }
}
