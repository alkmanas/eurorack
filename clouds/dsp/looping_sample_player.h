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
#include <cstdlib>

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

// Monsoon: length of the crossfade from one delay time to the next, in blocks
// (1 ms each).
const uint8_t kDelayFadeBlocks = 40;
// The delay times jump once the knob has moved by this share of its travel,
// so that its noise does not set off crossfades. With a clock, once the time
// is off by what this many blocks make on the clock's period.
const float kDelayKnobTolerance = 0.002f;
const float kDelayClockTolerance = 3.0f;
// Jitter expected from a clock that drives the jumps: this many blocks, plus
// this share of its period.
const int32_t kClockJitterBlocks = 6;
const float kClockJitter = 0.02f;
// What is left below that is made up slowly: at most this many samples per
// sample, which detunes the echoes by 3.5 cents at most.
const float kDelayCreep = 0.002f;
// With a clock, over about this long (in ms). Its period can only be counted
// in whole blocks, so the tempo worked out at each pulse moves a little, and
// making that up within a few ms bent the pitch at every pulse.
const float kDelayCreepTime = 1000.0f;
// Jumps shorter than this (in ms) are between two signals that are partly in
// step, low notes above all: the crossfade then leans towards gains that add
// up to 1, so that the level does not swell.
const float kDelayFadeFarJump = 5.0f;
// Share of the distance a slide covers in each sample.
const float kDelaySlide = 0.0005f;
// With a clock, a slide ends, and the creep takes over, once it moves slower
// than this (samples per sample, 0.35 cents): within half a sample.
const float kDelaySlideEnd = 0.0002f;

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
    tempo_ = 0;
    tap_delay_counter_ = 0;
    tap_counting_ = false;
    sample_rate_khz_ = static_cast<uint8_t>(sample_rate / 1000.0f);
    clock_folds_ = 0;
    clock_odd_ = 0;
    fade_blocks_ = 0;
    fade_ = false;
    fade_r_ = false;
    slide_ = false;
    slide_r_ = false;
    clocked_ = false;
    synchronized_ = false;
    tail_duration_ = 1.0f;
    loop_restarted_ = false;
    frozen_ = false;
    was_reverse_ = false;
    entering_ = false;
    old_left_ = 0;
    step_left_ = 0;
    last_[0] = last_[1] = 0.0f;
    step_[0] = step_[1] = 0.0f;
  }

  inline bool synchronized() const { return synchronized_; }

  // Delay time actually heard right now on the left, in samples (during a
  // crossfade, the one that fades in).
  inline float current_delay() const { return current_delay_; }

  // Monsoon: how far apart the delay times heard on the two sides are: from 0
  // for the same time to 1 for |range| samples or more. Follows a crossfade.
  float taps_apart(float range) const {
    float apart = Apart(current_delay_, current_delay_r_, range);
    if (fade_blocks_) {
      const float from = Apart(
          fade_ ? tail_start_ : current_delay_,
          fade_r_ ? tail_start_r_ : current_delay_r_,
          range);
      apart += (from - apart) * static_cast<float>(fade_blocks_) /
          static_cast<float>(kDelayFadeBlocks);
    }
    return apart;
  }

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
  //
  // Going to a new delay time crossfades to a second playback position, again
  // and again while the knob moves, so the pitch of the echoes stays. With
  // |parameters.delay_move| the one position slides there instead, which is
  // what Clouds does.
  //
  // With a clock the distance left to each delay time is carried from block
  // to block apart from the time itself, and the read positions are worked
  // out in fixed point: at long delays a float cannot hold the small steps of
  // a slide's end or of the creep, which then moved in steps of 13.6 cents
  // and stopped up to 8 samples short.
  template<Resolution resolution>
  void Play(
      const AudioBuffer<resolution>* buffer,
      const Parameters& parameters,
      float ping_pong_from,
      float ping_pong_to,
      float* out, size_t size) {
    // Going in and out of FREEZE, or turning a frozen loop round, used to jump
    // from one place in the memory to another. Now what was playing goes on
    // for kCrossfadeDuration samples and fades out under the new.
    const bool reverse = parameters.granular.reverse;
    bool cut_short = false;
    entering_ = false;
    if (parameters.freeze != frozen_ || (frozen_ && reverse != was_reverse_)) {
      // A fade that this one interrupts leaves a step: see below.
      cut_short = old_left_ != 0 ||
          (frozen_ ? phase_ < tail_duration_ : fade_blocks_ != 0);
      KeepOld(parameters, buffer->size() - kCrossfadeDuration, ping_pong_from);
    }
    PlayNew(buffer, parameters, ping_pong_from, ping_pong_to, out, size);
    frozen_ = parameters.freeze;
    was_reverse_ = reverse;

    if (old_left_) {
      const AudioBuffer<resolution>& buffer_r = buffer[num_channels_ - 1];
      // The old place is counted from the head, which moves while recording.
      if (!frozen_) {
        old_delay_ += size;
        old_delay_r_ += size;
      }
      const int32_t head = (buffer->head() - 4 + buffer->size()) << 12;
      // The oldest sample there is: further back is outside the memory.
      const float oldest = static_cast<float>(buffer->size() - 4);
      for (size_t i = 0; i < size && old_left_; ++i) {
        const float gain = static_cast<float>(--old_left_) / kCrossfadeDuration;
        old_delay_ -= old_speed_;
        CONSTRAIN(old_delay_, 0.0f, oldest);
        old_delay_r_ -= old_speed_;
        CONSTRAIN(old_delay_r_, 0.0f, oldest);
        const float l = ReadAt(
            buffer[0], head - static_cast<int32_t>(old_delay_ * 4096.0f));
        const float r = ReadAt(
            buffer_r, head - static_cast<int32_t>(old_delay_r_ * 4096.0f));
        out[2 * i] += (l - out[2 * i]) * gain;
        out[2 * i + 1] += (r - out[2 * i + 1]) * gain;
      }
    }

    // The step left where one fade cut another short is let down gently.
    if (cut_short) {
      step_[0] = last_[0] - out[0];
      step_[1] = last_[1] - out[1];
      step_left_ = static_cast<uint8_t>(kCrossfadeDuration);
    }
    for (size_t i = 0; i < size && step_left_; ++i) {
      const float gain = static_cast<float>(step_left_--) / kCrossfadeDuration;
      out[2 * i] += step_[0] * gain;
      out[2 * i + 1] += step_[1] * gain;
    }
    last_[0] = out[2 * size - 2];
    last_[1] = out[2 * size - 1];
  }

 private:
  // Where the sound that is being left goes on, for Play(): how far behind the
  // recording head, and how fast it moves.
  void KeepOld(const Parameters& parameters, int32_t max_delay, float chained) {
    if (frozen_) {
      old_speed_ = synchronized_ ? 1.0f : SemitonesToRatio(parameters.pitch);
      float behind = loop_duration_ - phase_;
      if (was_reverse_) {
        old_speed_ = -old_speed_;
        behind = phase_;
      }
      old_delay_ = loop_point_ + behind;
      old_delay_r_ = loop_point_r_ + behind;
    } else {
      old_speed_ = 1.0f;
      old_delay_ = current_delay_;
      old_delay_r_ = current_delay_r_;
      if (num_channels_ == 1 && chained > 0.5f) {  // the mono ping-pong
        old_delay_ = std::min(
            old_delay_ + old_delay_r_, static_cast<float>(max_delay));
      }
      entering_ = true;
    }
    old_left_ = static_cast<uint8_t>(kCrossfadeDuration);
  }

  template<Resolution resolution>
  void PlayNew(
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
        // Monsoon: the tempo is worked out at each pulse, before
        // |synchronized_| and |tap_delay_| change (it reads them).
        tempo_ = TrackTempo(tap_delay_counter_, size);
        synchronized_ = true;
        tap_delay_ = tap_delay_counter_;
        // A beat just after a frozen loop's own restart would cut its crossfade
        // off, which clicks: that restart serves for the beat.
        if (!parameters.freeze || phase_ >= tail_duration_) {
          loop_reset_ = phase_;
          phase_ = 0.0f;
        }
      }
      tap_counting_ = true;
      tap_delay_counter_ = 0;
    }

    float clock_period = 0.0f;
    if (synchronized_) {
      // Monsoon: frozen or with Write held a new tempo is followed gently (a
      // slide), otherwise at once (a jump). The small corrections that
      // TrackTempo() makes at the pulses are followed gently either way:
      // taken at once, each would bend the pitch a little more as it creeps.
      const int32_t correction = static_cast<int32_t>(
          kDelayClockTolerance * static_cast<float>(size));
      if (parameters.freeze || parameters.delay_move == DELAY_MOVE_SLIDE ||
          std::abs(tempo_ - smoothed_tap_delay_) <= correction) {
        smoothed_tap_delay_ += 0.01f * (tempo_ - smoothed_tap_delay_);
        // Monsoon: the line above truncates, so rising to the period this
        // settled up to 99 samples (3 ms) short of it: every repeat came a
        // little early. From above it already settled exactly.
        if (smoothed_tap_delay_ < tempo_) {
          ++smoothed_tap_delay_;
        }
      } else {
        smoothed_tap_delay_ = tempo_;
      }
      clock_period = FoldClockPeriod(max_delay);
    }

    const AudioBuffer<resolution>& buffer_r = buffer[num_channels_ - 1];

    if (!parameters.freeze) {
      float ping_pong = ping_pong_from;
      const float ping_pong_increment =
          (ping_pong_to - ping_pong_from) / static_cast<float>(size);
      const bool chain = num_channels_ == 1 &&
          (ping_pong_from > 0.0f || ping_pong_to > 0.0f);

      const DelayMove move = static_cast<DelayMove>(parameters.delay_move);
      float tolerance, tolerance_r;
      const float target_delay = DelayTime(
          parameters.position, max_delay, clock_period, size,
          current_delay_, &tolerance);
      const float target_delay_r = DelayTime(
          parameters.density, max_delay, clock_period, size,
          current_delay_r_, &tolerance_r);
      // How far each side is from its delay time. Monsoon: with a clock, from
      // the distance carried on from the last block (see above), unless the
      // clock has just started or the loop was just unfrozen.
      float error = target_delay - current_delay_;
      float error_r = target_delay_r - current_delay_r_;
      if (synchronized_ && clocked_) {
        error = (target_delay - clock_target_) + clock_error_;
        error_r = (target_delay_r - clock_target_r_) + clock_error_r_;
      }
      clocked_ = synchronized_;
      const bool moved = fabsf(error) > tolerance;
      const bool moved_r = fabsf(error_r) > tolerance_r;
      if (clocked_) {
        slide_ = SlideClocked(move, moved, error, slide_);
        slide_r_ = SlideClocked(move, moved_r, error_r, slide_r_);
      } else {
        slide_ = Slide(move, moved, slide_);
        slide_r_ = Slide(move, moved_r, slide_r_);
      }

      const bool jump = moved && !slide_;
      const bool jump_r = moved_r && !slide_r_;
      if (fade_blocks_ == 0 && (jump || jump_r)) {
        fade_ = jump;
        fade_r_ = jump_r;
        if (jump) {
          tail_start_ = current_delay_;
          current_delay_ = target_delay;
          error = 0.0f;
        }
        if (jump_r) {
          tail_start_r_ = current_delay_r_;
          current_delay_r_ = target_delay_r;
          error_r = 0.0f;
        }
        fade_blocks_ = kDelayFadeBlocks;
      }

      // Gains of the positions that fade in and out.
      float gain_in = 1.0f;
      float gain_out = 0.0f;
      float gain_in_increment = 0.0f;
      float gain_out_increment = 0.0f;
      if (fade_blocks_) {
        float far = std::max(
            fade_ ? fabsf(current_delay_ - tail_start_) : 0.0f,
            fade_r_ ? fabsf(current_delay_r_ - tail_start_r_) : 0.0f);
        far /= kDelayFadeFarJump * static_cast<float>(sample_rate_khz_);
        if (far > 1.0f) {
          far = 1.0f;
        }
        FadeGains(fade_blocks_, far, &gain_in, &gain_out);
        --fade_blocks_;
        float gain_in_to, gain_out_to;
        FadeGains(fade_blocks_, far, &gain_in_to, &gain_out_to);
        const float scale = 1.0f / static_cast<float>(size);
        gain_in_increment = (gain_in_to - gain_in) * scale;
        gain_out_increment = (gain_out_to - gain_out) * scale;
      } else {
        fade_ = false;
        fade_r_ = false;
      }

      const float slide = slide_ ? kDelaySlide : 0.0f;
      const float slide_r = slide_r_ ? kDelaySlide : 0.0f;
      const float creep_gain = clocked_
          ? 1.0f / (kDelayCreepTime * static_cast<float>(sample_rate_khz_))
          : kDelaySlide;
      const float creep = slide_ ? 0.0f : Creep(error, creep_gain);
      const float creep_r = slide_r_ ? 0.0f : Creep(error_r, creep_gain);

      if (clocked_) {
        const int32_t target = Fixed(target_delay);
        const int32_t target_r = Fixed(target_delay_r);
        const int32_t tail = Fixed(tail_start_);
        const int32_t tail_r = Fixed(tail_start_r_);
        const int32_t max_delay_fixed = max_delay << 12;
        while (size--) {
          error -= slide * error + creep;
          error_r -= slide_r * error_r + creep_r;
          const int32_t delay = target - Fixed(error);
          const int32_t delay_r = target_r - Fixed(error_r);
          const int32_t head =
              (buffer->head() - 4 - size + buffer->size()) << 12;

          ping_pong += ping_pong_increment;
          float l = ReadLeftFixed(
              buffer[0], head, delay, delay_r, chain, ping_pong,
              max_delay_fixed);
          float r = ReadAt(buffer_r, head - delay_r);
          if (fade_ || (chain && fade_r_)) {
            l = l * gain_in + gain_out * ReadLeftFixed(
                buffer[0], head,
                fade_ ? tail : delay, fade_r_ ? tail_r : delay_r,
                chain, ping_pong, max_delay_fixed);
          }
          if (fade_r_) {
            r = r * gain_in + gain_out * ReadAt(buffer_r, head - tail_r);
          }
          gain_in += gain_in_increment;
          gain_out += gain_out_increment;
          *out++ = l;
          *out++ = r;
        }
        current_delay_ = target_delay - error;
        current_delay_r_ = target_delay_r - error_r;
        clock_target_ = target_delay;
        clock_target_r_ = target_delay_r;
        clock_error_ = error;
        clock_error_r_ = error_r;
        phase_ = 0.0f;
        return;
      }

      // Added up apart from the delay times, of which they are too small a
      // part to be added to them in every sample.
      float crept = 0.0f;
      float crept_r = 0.0f;
      while (size--) {
        current_delay_ += slide * (target_delay - current_delay_);
        current_delay_r_ += slide_r * (target_delay_r - current_delay_r_);
        crept += creep;
        crept_r += creep_r;
        const float delay = current_delay_ + crept;
        const float delay_r = current_delay_r_ + crept_r;
        const int32_t head = (buffer->head() - 4 - size + buffer->size()) << 12;

        ping_pong += ping_pong_increment;
        float l = ReadLeft(
            buffer[0], head, delay, delay_r, chain, ping_pong, max_delay);
        float r = Read(buffer_r, head, delay_r);
        if (fade_ || (chain && fade_r_)) {
          l = l * gain_in + gain_out * ReadLeft(
              buffer[0], head,
              fade_ ? tail_start_ : delay, fade_r_ ? tail_start_r_ : delay_r,
              chain, ping_pong, max_delay);
        }
        if (fade_r_) {
          r = r * gain_in + gain_out * Read(buffer_r, head, tail_start_r_);
        }
        gain_in += gain_in_increment;
        gain_out += gain_out_increment;
        *out++ = l;
        *out++ = r;
      }
      current_delay_ += crept;
      current_delay_r_ += crept_r;
      phase_ = 0.0f;
    } else {
      fade_blocks_ = 0;  // |tail_start_| serves the loop now
      clocked_ = false;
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
        ONE_POLE(smoothed_tap_delay_, tempo_, 0.00001f);

        if (phase_ >= loop_duration_ || phase_ == 0.0f) {
          if (phase_ >= loop_duration_) {
            loop_reset_ = loop_duration_;
          }
          if (loop_reset_ >= loop_duration_) {
            loop_reset_ = loop_duration_;
          }
          // A loop in reverse goes on backwards while it fades out.
          const float behind = parameters.granular.reverse
              ? loop_reset_
              : loop_duration_ - loop_reset_;
          tail_start_ = behind + loop_point_;
          tail_start_r_ = behind + loop_point_r_;
          phase_ = 0.0f;
          tail_duration_ = std::min(
              kCrossfadeDuration,
              kCrossfadeDuration * phase_increment);
          if (entering_) {
            tail_duration_ = 0.0f;  // Play() fades the first one in
            entering_ = false;
          }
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
          const float moved = parameters.granular.reverse ? phase_ : -phase_;
          // In reverse it could run out of the memory's old end.
          const float oldest = static_cast<float>(buffer->size() - 4);
          position = delay_int - static_cast<int32_t>(
                std::min(moved + tail_start_, oldest) * 4096.0f);
          position_r = delay_int - static_cast<int32_t>(
                std::min(moved + tail_start_r_, oldest) * 4096.0f);
          out[0] += buffer[0].ReadHermite((position >> 12), position << 4) *
              gain;
          out[1] += buffer_r.ReadHermite((position_r >> 12), position_r << 4) *
              gain;
        }
        out += 2;
      }
    }
  }
  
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
  // its period. |tolerance|: how far from it the time |heard| may be without
  // a jump.
  float DelayTime(
      float knob,
      int32_t max_delay,
      float clock_period,
      size_t size,
      float heard,
      float* tolerance) const {
    const float min_tolerance = 4.0f;
    if (!synchronized_) {
      *tolerance = min_tolerance +
          2.0f * kDelayKnobTolerance * knob * max_delay;
      return knob * knob * max_delay;
    }
    const float jitter = kDelayClockTolerance * static_cast<float>(size) /
        static_cast<float>(smoothed_tap_delay_);
    const float time = ClockMultiple(knob, max_delay, clock_period);
    *tolerance = min_tolerance + jitter * time;
    if (fabsf(time - heard) > *tolerance) {
      // A knob resting on the edge between two multiples: its noise would
      // jump (or with Write held, slide) back and forth between them, so the
      // one heard is kept.
      for (int32_t i = -1; i <= 1; i += 2) {
        const float next = ClockMultiple(
            knob + static_cast<float>(i) * kDelayKnobTolerance,
            max_delay, clock_period);
        const float next_tolerance = min_tolerance + jitter * next;
        if (fabsf(next - heard) <= next_tolerance) {
          *tolerance = next_tolerance;
          return next;
        }
      }
    }
    return time;
  }

  // Monsoon: whether a side slides to its delay time. A slide starts when the
  // time has |moved|, not just because it may (the little that is left to
  // make up would bend the pitch), and then lasts as long as it may.
  static bool Slide(DelayMove move, bool moved, bool sliding) {
    return move == DELAY_MOVE_SLIDE
        ? moved || sliding
        : move == DELAY_MOVE_FINISH_SLIDE && moved && sliding;
  }

  // Monsoon: the same with a clock (see Play()). A slide also ends once it is
  // within half a sample (kDelaySlideEnd), so the pitch does not step when
  // the creep takes over; until then it goes on after Write is let go.
  static bool SlideClocked(
      DelayMove move, bool moved, float error, bool sliding) {
    const bool going = sliding && fabsf(error) * kDelaySlide > kDelaySlideEnd;
    return move == DELAY_MOVE_SLIDE
        ? moved || going
        : move == DELAY_MOVE_FINISH_SLIDE && going;
  }

  // Monsoon: a delay time in fixed point (12 bits of fraction), as the read
  // positions are.
  static inline int32_t Fixed(float delay) {
    return static_cast<int32_t>(delay * 4096.0f);
  }

  // Monsoon: part of taps_apart().
  static float Apart(float delay, float delay_r, float range) {
    const float apart = fabsf(delay - delay_r) / range;
    return apart > 1.0f ? 1.0f : apart;
  }

  // Monsoon: gains for the crossfade, |blocks_left| before its end. For a
  // |far| jump (1) the two signals are unrelated, so these are a quarter of a
  // sine and of a cosine, which keep the sum of the powers. For a close one
  // (towards 0) they are in step, so these are their squares, which add up
  // to 1.
  static void FadeGains(
      uint8_t blocks_left, float far, float* in, float* out) {
    const float phase = 0.25f - 0.25f * static_cast<float>(blocks_left) /
        static_cast<float>(kDelayFadeBlocks);
    const float s = Interpolate(lut_sin, phase, 1024.0f);
    const float c = Interpolate(lut_sin, phase + 0.25f, 1024.0f);
    *in = s * (s + far * (1.0f - s));
    *out = c * (c + far * (1.0f - c));
  }

  // Monsoon: how much of a small |error| to make up in each sample: a share
  // of it (|gain|), within kDelayCreep.
  static float Creep(float error, float gain) {
    float creep = gain * error;
    CONSTRAIN(creep, -kDelayCreep, kDelayCreep);
    return creep;
  }

  template<Resolution resolution>
  static inline float ReadAt(
      const AudioBuffer<resolution>& buffer, int32_t position) {
    return buffer.ReadHermite((position >> 12), position << 4);
  }

  template<Resolution resolution>
  static inline float Read(
      const AudioBuffer<resolution>& buffer, int32_t head, float delay) {
    return ReadAt(buffer, head - Fixed(delay));
  }

  // Monsoon: the left side. |chain|: the mono ping-pong (see Play()), by
  // |ping_pong|.
  template<Resolution resolution>
  static inline float ReadLeft(
      const AudioBuffer<resolution>& buffer,
      int32_t head,
      float delay,
      float delay_r,
      bool chain,
      float ping_pong,
      int32_t max_delay) {
    if (!chain) {
      return Read(buffer, head, delay);
    }
    float chained = delay + delay_r;
    if (chained > max_delay) {
      chained = max_delay;
    }
    float l = Read(buffer, head, chained);
    if (ping_pong < 1.0f) {
      const float unchained = Read(buffer, head, delay);
      l = unchained + ping_pong * (l - unchained);
    }
    return l;
  }

  // Monsoon: ReadLeft() with the delays in fixed point, as with a clock.
  template<Resolution resolution>
  static inline float ReadLeftFixed(
      const AudioBuffer<resolution>& buffer,
      int32_t head,
      int32_t delay,
      int32_t delay_r,
      bool chain,
      float ping_pong,
      int32_t max_delay) {
    if (!chain) {
      return ReadAt(buffer, head - delay);
    }
    float l = ReadAt(buffer, head - std::min(delay + delay_r, max_delay));
    if (ping_pong < 1.0f) {
      const float unchained = ReadAt(buffer, head - delay);
      l = unchained + ping_pong * (l - unchained);
    }
    return l;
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

  // Monsoon: the clock's period, from the |period| that a pulse just ended
  // and the one before it (|tap_delay_|). Following each of them would make
  // the delay times jump with the jitter of the pulses.
  int32_t TrackTempo(int32_t period, int32_t block_size) {
    const int32_t tracked = tempo_;
    const int32_t error = period - tracked;
    const int32_t jitter = kClockJitterBlocks * block_size +
        static_cast<int32_t>(kClockJitter * static_cast<float>(tracked));
    clock_odd_ <<= 1;
    if (!synchronized_ || (std::abs(period - tap_delay_) <= block_size &&
        std::abs(error) > block_size)) {
      // The first period, or twice the same one: a new tempo.
      return period;
    } else if (std::abs(error) <= jitter) {
      // Rounded up, to settle exactly.
      return tracked + (error + (error > 0 ? 3 : -3)) / 4;
    } else if (std::abs(tap_delay_ - tracked) <= jitter &&
        !(clock_odd_ & 4)) {
      // One odd pulse, or the first one at a new tempo: the next one tells.
      clock_odd_ |= 1;
      return tracked;
    } else {
      // Long and short periods in turn: a swung clock.
      return (period + tap_delay_) / 2;
    }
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
  // The delay time heard (during a crossfade, the one that fades in).
  float current_delay_;
  float current_delay_r_;  // Monsoon: the right channel's (DENSITY)
  // Monsoon: with a clock, the last block's delay times, and the distance
  // left to them (see Play()).
  float clock_target_;
  float clock_target_r_;
  float clock_error_;
  float clock_error_r_;

  float loop_point_;
  float loop_point_r_;  // Monsoon: the right channel's (DENSITY)
  // What fades out at the start of a frozen loop. Monsoon: or, when not
  // frozen, the delay time that fades out (for |fade_blocks_| more blocks).
  float tail_start_r_;  // Monsoon: the right channel's
  float loop_duration_;
  float tail_start_;
  float tail_duration_;
  float loop_reset_;

  // Going in and out of FREEZE (see Play()).
  float old_delay_;
  float old_delay_r_;
  float old_speed_;
  float last_[2];
  float step_[2];
  uint8_t old_left_;
  uint8_t step_left_;
  bool frozen_ : 1;
  bool was_reverse_ : 1;
  bool entering_ : 1;

  // Monsoon: packed (bit fields, and bytes below) to make room for the
  // right channel's state above.
  bool synchronized_ : 1;
  bool loop_restarted_ : 1;
  bool tap_counting_ : 1;  // Monsoon: a pulse started the count
  // Monsoon: which sides crossfade to a new delay time, and which slide.
  bool fade_ : 1;
  bool fade_r_ : 1;
  bool slide_ : 1;
  bool slide_r_ : 1;
  bool clocked_ : 1;  // Monsoon: the last block ran with a clock
  uint8_t clock_folds_ : 4;  // Monsoon: times the clock was divided by 2
  uint8_t clock_odd_ : 4;  // Monsoon: which of the last pulses did not fit
  uint8_t fade_blocks_;  // Monsoon: left in the crossfade
  uint8_t num_channels_ : 2;
  uint8_t sample_rate_khz_ : 6;  // Monsoon: the processing rate, 32 or 16

  int32_t tap_delay_;
  int32_t tempo_;  // Monsoon: the clock's period, from TrackTempo()
  int32_t smoothed_tap_delay_;
  int32_t tap_delay_counter_;

  DISALLOW_COPY_AND_ASSIGN(LoopingSamplePlayer);
};

}  // namespace clouds

#endif  // CLOUDS_DSP_LOOPING_SAMPLE_PLAYER_H_
