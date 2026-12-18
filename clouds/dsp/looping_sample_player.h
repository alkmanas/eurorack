// Copyright 2014 Olivier Gillet.
//
// Author: Olivier Gillet (ol.gillet@gmail.com)
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
// 
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
// 
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.
// 
// See http://creativecommons.org/licenses/MIT/ for more information.
//
// -----------------------------------------------------------------------------
//
// Naive playback of audio stored in a buffer.

#ifndef CLOUDS_DSP_LOOPING_SAMPLE_PLAYER_H_
#define CLOUDS_DSP_LOOPING_SAMPLE_PLAYER_H_

#include "stmlib/stmlib.h"

#include <algorithm>

#include "stmlib/dsp/units.h"

#include "clouds/dsp/audio_buffer.h"
#include "clouds/dsp/frame.h"
#include "clouds/dsp/parameters.h"

#include "clouds/resources.h"

namespace clouds {

const float kCrossfadeDuration = 64.0f;
const int kMultDivSteps = 16;
const float kMultDivs[kMultDivSteps] = {
  1.0f/16.0f, 3.0f/32.0f, 1.0f/8.0f, 3.0f/16.0f,
  1.0f/4.0f, 3.0f/8.0f, 1.0f/2.0f, 3.0f/4.0f,
  1.0f,
  3.0f/2.0f, 2.0f/1.0f, 3.0f/1.0f, 4.0f/1.0f,
  6.0f/1.0f, 8.0f/1.0f, 12.0f/1.0f
};

// Monsoon: the slowest clock the delay follows, in seconds. A slower one
// (or a single pulse) leaves the delay on the knob.
const float kMaxClockPeriod = 16.0f;
// A clock slower than the memory is divided until it fits. Dividing it less
// again needs this much room, so that a period close to a boundary does not
// make the delay jump back and forth with the timing jitter of the pulses.
const float kClockFoldHysteresis = 0.98f;

using namespace stmlib;

class LoopingSamplePlayer {
 public:
  LoopingSamplePlayer() { }
  ~LoopingSamplePlayer() { }
  
  // |sample_rate|: the processing rate, which the counters are in.
  void Init(int32_t num_channels, float sample_rate) {
    num_channels_ = num_channels;
    phase_ = 0.0f;
    current_delay_ = 0.0f;
    current_delay_r_ = 0.0f;
    loop_point_ = 0.0f;
    loop_point_r_ = 0.0f;
    tail_start_r_ = 0.0f;
    loop_duration_ = 0.0f;
    tap_delay_ = 0;
    tap_delay_counter_ = 0;
    tap_counting_ = false;
    sample_rate_khz_ = static_cast<uint8_t>(sample_rate / 1000.0f);
    clock_folds_ = 0;
    synchronized_ = false;
    tail_duration_ = 1.0f;
    loop_restarted_ = false;
  }

  inline bool synchronized() const { return synchronized_; }

  // Delay time actually heard right now on the left, in samples (glides to
  // the target).
  inline float current_delay() const { return current_delay_; }
  // Monsoon: the same on the right.
  inline float current_delay_r() const { return current_delay_r_; }

  // True if the frozen loop restarted during the last Play().
  inline bool loop_restarted() const { return loop_restarted_; }
  
  // Monsoon: two delay times, POSITION for the left channel and DENSITY for
  // the right one (each the start of its own loop when frozen). In stereo
  // each channel plays its own recording: the ping-pong is made by crossing
  // the feedback (GranularProcessor::Process()). In mono (one recording) the
  // ping-pong is made here: the left channel then plays the recording at the
  // two times added, and only it is fed back, so the echoes alternate:
  // right after DENSITY's time, left after POSITION's more, and so on.
  // |ping_pong_from| and |ping_pong_to|: how much of that, at the start and
  // the end of the block (0 to 1, a fade when they differ).
  template<Resolution resolution>
  void Play(
      const AudioBuffer<resolution>* buffer,
      const Parameters& parameters,
      float ping_pong_from,
      float ping_pong_to,
      float* out, size_t size) {

    loop_restarted_ = false;
    int32_t max_delay = buffer->size() - kCrossfadeDuration;
    // Monsoon: clock sync. Upstream restarted the count whenever it passed
    // the longest delay, so a clock slower than the memory was measured as
    // its period minus the memory, and the delay jumped between that and the
    // knob's value on every pulse. Now the whole period is counted, a pulse
    // that does not end a counted period only starts one, and the sync is
    // dropped when the clock stops: about two periods without a pulse (never
    // sooner than before, after the longest delay).
    if (tap_counting_) {
      tap_delay_counter_ += size;
      if (tap_delay_counter_ >
          static_cast<int32_t>(kMaxClockPeriod * 1000.0f) * sample_rate_khz_) {
        tap_counting_ = false;
      }
    }
    if (synchronized_ && (!tap_counting_ ||
        tap_delay_counter_ > std::max(max_delay, 2 * tap_delay_))) {
      synchronized_ = false;
      tap_counting_ = false;
    }
    if (parameters.trigger) {
      if (tap_counting_ && tap_delay_counter_ > 128) {
        synchronized_ = true;
        tap_delay_ = tap_delay_counter_;
        loop_reset_ = phase_;
        phase_ = 0.0f;
      }
      tap_counting_ = true;
      tap_delay_counter_ = 0;
    }

    float clock_period = 0.0f;
    if (synchronized_) {
      smoothed_tap_delay_ += 0.01f * (tap_delay_ - smoothed_tap_delay_);
      // Monsoon: the line above truncates, so rising to the period this
      // settled up to 99 samples (3 ms) short of it: every repeat came a
      // little early. From above it already settled exactly.
      if (smoothed_tap_delay_ < tap_delay_) {
        ++smoothed_tap_delay_;
      }
      clock_period = FoldClockPeriod(max_delay);
    }

    const float target_delay = DelayTime(
        parameters.position, max_delay, clock_period);
    const float target_delay_r = DelayTime(
        parameters.density, max_delay, clock_period);
    const AudioBuffer<resolution>& buffer_r = buffer[num_channels_ - 1];

    if (!parameters.freeze) {
      float ping_pong = ping_pong_from;
      const float ping_pong_increment =
          (ping_pong_to - ping_pong_from) / static_cast<float>(size);
      const bool chain = num_channels_ == 1 &&
          (ping_pong_from > 0.0f || ping_pong_to > 0.0f);
      while (size--) {
        float error = (target_delay - current_delay_);
        float delay = current_delay_ + 0.0005f * error;
        current_delay_ = delay;
        current_delay_r_ += 0.0005f * (target_delay_r - current_delay_r_);
        const int32_t head = (buffer->head() - 4 - size + buffer->size()) << 12;
        const int32_t delay_int = head -
            static_cast<int32_t>(delay * 4096.0f);
        const int32_t delay_int_r = head -
            static_cast<int32_t>(current_delay_r_ * 4096.0f);

        float l;
        if (chain) {
          ping_pong += ping_pong_increment;
          float chained = delay + current_delay_r_;
          if (chained > max_delay) {
            chained = max_delay;
          }
          const int32_t chained_int = head -
              static_cast<int32_t>(chained * 4096.0f);
          l = buffer[0].ReadHermite((chained_int >> 12), chained_int << 4);
          if (ping_pong < 1.0f) {
            const float unchained = buffer[0].ReadHermite(
                (delay_int >> 12), delay_int << 4);
            l = unchained + ping_pong * (l - unchained);
          }
        } else {
          l = buffer[0].ReadHermite((delay_int >> 12), delay_int << 4);
        }
        *out++ = l;
        *out++ = buffer_r.ReadHermite((delay_int_r >> 12), delay_int_r << 4);
      }
      phase_ = 0.0f;
    } else {
      const float d = parameters.size;
      const float loop_duration = synchronized_
          ? ClockMultiple(d, max_delay, clock_period)
          : (0.01f + 0.99f * d * d) * max_delay;
      const float loop_point = LoopPoint(
          parameters.position, max_delay, loop_duration);
      const float loop_point_r = LoopPoint(
          parameters.density, max_delay, loop_duration);
      float phase_increment = synchronized_
          ? 1.0f
          : SemitonesToRatio(parameters.pitch);

      while (size--) {
        ONE_POLE(smoothed_tap_delay_, tap_delay_, 0.00001f);

        if (phase_ >= loop_duration_ || phase_ == 0.0f) {
          if (phase_ >= loop_duration_) {
            loop_reset_ = loop_duration_;
          }
          if (loop_reset_ >= loop_duration_) {
            loop_reset_ = loop_duration_;
          }
          tail_start_ = loop_duration_ - loop_reset_ + loop_point_;
          tail_start_r_ = loop_duration_ - loop_reset_ + loop_point_r_;
          phase_ = 0.0f;
          tail_duration_ = std::min(
              kCrossfadeDuration,
              kCrossfadeDuration * phase_increment);
          loop_point_ = loop_point;
          loop_point_r_ = loop_point_r;
          loop_duration_ = loop_duration;
          loop_restarted_ = true;
        }
        phase_ += phase_increment;
        
        float gain = 1.0f;
        if (tail_duration_ != 0.0f) {
          gain = phase_ / tail_duration_;
          CONSTRAIN(gain, 0.0f, 1.0f);
        }
        int32_t delay_int = (buffer->head() - 4 + buffer->size()) << 12;

        float ph = parameters.granular.reverse ?
          loop_duration_ - phase_ :
          phase_;

        int32_t position = delay_int - static_cast<int32_t>(
          (loop_duration_ - ph + loop_point_) * 4096.0f);
        int32_t position_r = delay_int - static_cast<int32_t>(
          (loop_duration_ - ph + loop_point_r_) * 4096.0f);
        out[0] = buffer[0].ReadHermite((position >> 12), position << 4) * gain;
        out[1] = buffer_r.ReadHermite((position_r >> 12), position_r << 4) *
            gain;

        if (gain != 1.0f) {
          gain = 1.0f - gain;
          position = delay_int - static_cast<int32_t>(
                (-phase_ + tail_start_) * 4096.0f);
          position_r = delay_int - static_cast<int32_t>(
                (-phase_ + tail_start_r_) * 4096.0f);
          out[0] += buffer[0].ReadHermite((position >> 12), position << 4) *
              gain;
          out[1] += buffer_r.ReadHermite((position_r >> 12), position_r << 4) *
              gain;
        }
        out += 2;
      }
    }
  }
  
 private:
  // Monsoon: the multiple or division of the clock period a knob picks
  // (POSITION, DENSITY or SIZE), or the next shorter one that fits in the
  // memory.
  static float ClockMultiple(float knob, int32_t max_delay, float clock_period) {
    int index = roundf(knob * static_cast<float>(kMultDivSteps));
    CONSTRAIN(index, 0, kMultDivSteps-1);
    float time;
    do time = kMultDivs[index--] * clock_period;
    while (time > max_delay && index >= 0);
    return time;
  }

  // Monsoon: a delay time from a knob (POSITION or DENSITY), in samples:
  // from 0 to the whole memory, or with a clock a multiple or division of
  // its period.
  float DelayTime(float knob, int32_t max_delay, float clock_period) const {
    return synchronized_
        ? ClockMultiple(knob, max_delay, clock_period)
        : knob * knob * max_delay;
  }

  // Monsoon: where a frozen loop starts, from a knob (POSITION or DENSITY).
  static float LoopPoint(float knob, int32_t max_delay, float loop_duration) {
    float loop_point = knob * max_delay * 15.0f / 16.0f;
    loop_point += kCrossfadeDuration;
    if (loop_point + loop_duration >= max_delay) {
      loop_point = max_delay - loop_duration;
    }
    return loop_point;
  }

  // Monsoon: the clock period, divided by 2, 4, ... until it fits in the
  // memory. The knobs then pick multiples and divisions of it, as they do
  // for a faster clock, so the table's 1x entry always fits.
  float FoldClockPeriod(int32_t max_delay) {
    float period = static_cast<float>(smoothed_tap_delay_);
    uint8_t folds = 0;
    while (period > max_delay ||
           (folds < clock_folds_ && period > kClockFoldHysteresis * max_delay)) {
      period *= 0.5f;
      ++folds;
    }
    clock_folds_ = folds;
    return period;
  }

  float phase_;
  float current_delay_;
  float current_delay_r_;  // Monsoon: the right channel's (DENSITY)

  float loop_point_;
  float loop_point_r_;  // Monsoon: the right channel's (DENSITY)
  float tail_start_r_;  // Monsoon: the right channel's
  float loop_duration_;
  float tail_start_;
  float tail_duration_;
  float loop_reset_;

  // Monsoon: packed (bit fields, and bytes below) to make room for the
  // right channel's state above.
  bool synchronized_ : 1;
  bool loop_restarted_ : 1;
  bool tap_counting_ : 1;  // Monsoon: a pulse started the count
  uint8_t clock_folds_;  // Monsoon: times the clock was divided by 2
  uint8_t num_channels_;
  uint8_t sample_rate_khz_;  // Monsoon: the processing rate, 32 or 16

  int32_t tap_delay_;
  int32_t smoothed_tap_delay_;
  int32_t tap_delay_counter_;

  DISALLOW_COPY_AND_ASSIGN(LoopingSamplePlayer);
};

}  // namespace clouds

#endif  // CLOUDS_DSP_LOOPING_SAMPLE_PLAYER_H_
