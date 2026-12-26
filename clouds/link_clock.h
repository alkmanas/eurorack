// Rack Link receiver for a module that reads its clock or trigger jack once per audio block, about every 1 ms.
//
// Without the link the jack works as always: trigger() is each rising edge and gate() the jack's level. Once a whole
// frame of the link has come in, the jack is the link instead of 24 triggers a beat: trigger() is true once a beat, on
// the beat, gate() for 6 blocks from there, and state() is the key and scene.
//
// The same file is in shared/racklink of Custom_eurorack and in the module's own repo. C++98, no libraries.
#ifndef RACKLINK_LINK_CLOCK_H_
#define RACKLINK_LINK_CLOCK_H_

#include <string.h>

#include "racklink.h"

class LinkClock {
 public:
  enum {
    kBeat = 24,           // pulses
    kGateBlocks = 6,
    kSlowBlocks = 126,    // longer between two pulses (under 20 BPM) is not the link: it stopped, or is another clock
    kLostPulses = 168     // this many without a good frame (3 frames and a half) end the link
  };

  void Init() { memset(this, 0, sizeof(*this)); }

  // Once per block, with the jack's level.
  void Process(bool level) {
    const bool rise = level && !level_;
    const bool fall = !level && level_;
    level_ = level;
    trigger_ = rise;
    if (gate_blocks_) --gate_blocks_;
    if (since_rise_ < 255) ++since_rise_;

    if (rise) {
      if (since_rise_ > kSlowBlocks) {
        // The first pulse after a stop: a song that starts, starts on a beat. Two slow ones in a row: another clock.
        memset(&rx_, 0, sizeof(rx_));
        phase_ = kBeat - 1;
        if (slow_) locked_ = false;
        slow_ = true;
      } else {
        slow_ = false;
      }
      since_rise_ = 0;
      phase_ = phase_ >= kBeat - 1 ? 0 : phase_ + 1;
      if (lost_ < 255) ++lost_;
      if (rl_rx_rise(&rx_, &state_)) {  // a frame starts here, so a beat does
        locked_ = true;
        lost_ = 0;
        phase_ = 0;
      } else if (lost_ >= kLostPulses) {
        locked_ = false;
      }
      if (locked_) {
        trigger_ = phase_ == 0;
        if (trigger_) gate_blocks_ = kGateBlocks;
      }
    } else if (fall) {
      rl_rx_fall(&rx_, since_rise_ >= RL_THRESHOLD_MS);
      // Just past a frame's opening 1111110, its 7th pulse: the song was started again, or a pulse was lost.
      if (rx_.count == 1) phase_ = 6;
    }
  }

  bool trigger() const { return trigger_; }
  bool gate() const { return locked_ ? gate_blocks_ != 0 : level_; }
  bool locked() const { return locked_; }
  // The last one received: it stays when the link stops, and is all 0 before the first.
  const rl_state& state() const { return state_; }

 private:
  rl_rx rx_;
  rl_state state_;
  uint8_t phase_;         // the last pulse's place in its beat
  uint8_t since_rise_;    // blocks
  uint8_t lost_;          // pulses since the last good frame
  uint8_t gate_blocks_;
  bool level_, trigger_, locked_, slow_;
};

#endif  // RACKLINK_LINK_CLOCK_H_
