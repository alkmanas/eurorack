// Copyright 2014 Olivier Gillet.
// Monsoon modifications: grain-cloud shimmer feeding the reverb.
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
// Pitch shifter for the shimmer that feeds the reverb in Looping delay.
//
// The Clouds PitchShifter reads its delay line with two heads that swap at a
// fixed rate (8 Hz at +12 with a 125 ms window). That makes the level pump at
// that rate, very regularly, and the heads cancel each other on some notes.
// It also reads 2x or 4x faster than it writes without filtering first, so
// everything above 8 kHz (+12) or 4 kHz (+24) comes back as inharmonic tones.
//
// This version:
// 1. Filters before shifting: a high-pass keeps bass out of the shimmer, and a
//    low-pass that follows the ratio keeps the shifted signal below Nyquist.
//    Then 4 allpasses smear attacks over about 30 ms, so the grains replay
//    a wash rather than a sharp attack.
// 2. Replaces the two heads with a cloud of overlapping Hann grains whose
//    length, start time, read position and detune (a few cents) are random,
//    so the remaining modulation is irregular and the reverb smooths it.
//    The output is normalised by the windows' power, as the grains add up
//    like uncorrelated signals.
// 3. Runs two independent grain clouds (voices) on the same delay line and
//    adds them, so twice as many grains blur each other.
//
// The result goes into the reverb's input, before its diffusers, which smear
// it again. Each grain replays an attack once: without the diffusion before
// and after shifting, those copies came out as a fast series of echoes.
//
// It also makes TUNE changes smooth: each grain keeps the ratio it started
// with, and during a transition a growing share of the new grains (spread
// evenly, not at random) take the new ratio, so the octaves crossfade over
// about kShimmerTransitionTime. Turning the
// shimmer on or off (TUNE to or from 0) fades it in or out over the same time.

#ifndef CLOUDS_DSP_FX_SHIMMER_SHIFTER_H_
#define CLOUDS_DSP_FX_SHIMMER_SHIFTER_H_

#include "stmlib/stmlib.h"

#include <cmath>

#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/filter.h"
#include "stmlib/dsp/units.h"

#include "clouds/dsp/frame.h"
#include "clouds/resources.h"

namespace clouds {

const float kShimmerSampleRate = 32000.0f;

// Longest delay line used (192 ms). The grain state, the allpasses and the
// line live in the correlator's memory plus the free workspace after it
// (12416 bytes in stereo, see GranularProcessor::Prepare), not in the
// always-allocated RAM, which is nearly full. In stereo that leaves 5081
// samples (159 ms) for the line.
const size_t kShimmerMaxBufferSize = 6144;

// The line is 16-bit and stores half the input level, so inputs up to +-2
// don't clip.
const float kShimmerStoreScale = 16384.0f;

// Samples kept clear of both ends of the delay line by the Hermite reads.
const float kShimmerMargin = 4.0f;

const int32_t kShimmerNumVoices = 2;
const int32_t kShimmerNumGrains = 4;  // slots per voice; about 3 overlap

// Mean grain length per voice, in samples (75 and 91 ms). Different lengths
// keep the two voices from falling into step.
const float kShimmerGrainSize[kShimmerNumVoices] = { 2400.0f, 2900.0f };
const float kShimmerOverlap = 3.0f;
const float kShimmerLengthJitter = 0.3f;  // +-30 %
const float kShimmerHopJitter = 0.3f;     // +-30 %
// A grain starts up to this many samples (12.5 ms) further back than needed.
// More spreads each attack's copies over a longer time, which sounds like
// echoes.
const float kShimmerPositionSpread = 400.0f;
// Random detune of each grain: 2^(4/1200) - 1, i.e. up to +-4 cents.
const float kShimmerDetune = 0.00231f;
// Below this window power the output is not boosted any further.
const float kShimmerPowerFloor = 0.35f;
// The normalisation gain is recomputed every this many samples (power of 2)
// and ramped in between: the windows change slowly, and a square root and a
// division cost about 30 cycles.
const uint32_t kShimmerGainUpdatePeriod = 8;

// TUNE changes crossfade over this time (seconds).
const float kShimmerTransitionTime = 0.5f;

// Wet amount against |pitch|: 0 below 0.3 semitone, 1 above 0.7 semitone.
const float kShimmerWetStart = 0.3f;
const float kShimmerWetFull = 0.7f;
// A pitch change at least this big (semitones) is a TUNE step and
// crossfades; smaller ones (V/OCT drift) are followed directly.
const float kShimmerStepThreshold = 0.5f;

// Pre-filter: 2-pole high-pass, and a 4-pole low-pass at kShimmerLowPassAt2x
// for +12, scaled by 2 / ratio above that, never above kShimmerLowPassMax.
const float kShimmerHighPass = 200.0f;
const float kShimmerLowPassAt2x = 6000.0f;
const float kShimmerLowPassMax = 12000.0f;

// Allpasses after the pre-filter, in one line of kShimmerDiffuserSize
// samples, like the reverb's input diffusers.
const int32_t kShimmerDiffuserSize = 1024;  // power of 2
const int32_t kShimmerNumDiffusers = 4;
const int32_t kShimmerDiffuserLength[kShimmerNumDiffusers] = {
  113, 199, 293, 401
};
const float kShimmerDiffusion = 0.65f;
// Inside the allpasses the signal can ring up to 1 / (1 - 0.65) = 2.9 times
// the input: they store a quarter of the level.
const float kShimmerDiffuserScale = 8192.0f;

class ShimmerShifter {
 public:
  ShimmerShifter() { }
  ~ShimmerShifter() { }

  // |memory| (4-byte aligned, |memory_size| bytes) holds the grain state,
  // the allpasses and the delay line.
  void Init(void* memory, size_t memory_size) {
    voices_ = static_cast<Voice*>(memory);
    diffuser_ = reinterpret_cast<int16_t*>(voices_ + kShimmerNumVoices);
    buffer_ = diffuser_ + kShimmerDiffuserSize;
    // The line has 3 guard samples at the end that repeat the first 3, so a
    // 4-point read never wraps in the middle.
    size_t size = (memory_size - sizeof(Voice) * kShimmerNumVoices) /
        sizeof(int16_t) - 3 - kShimmerDiffuserSize;
    size_ = size < kShimmerMaxBufferSize ? size : kShimmerMaxBufferSize;
    hp_.Init();
    lp_[0].Init();
    lp_[1].Init();
    Clear();
  }

  void Clear() {
    for (size_t i = 0; i < size_ + 3; ++i) {
      buffer_[i] = 0;
    }
    for (int32_t i = 0; i < kShimmerDiffuserSize; ++i) {
      diffuser_[i] = 0;
    }
    diffuser_head_ = 0;
    head_ = 0;
    gain_counter_ = 0;
    hp_.Reset();
    lp_[0].Reset();
    lp_[1].Reset();
    ratio_old_ = ratio_new_ = 1.0f;
    pitch_new_ = 0.0f;
    xfade_ = 1.0f;
    wet_ = wet_target_ = 0.0f;
    ResetVoices();
    UpdateFilters();
  }

  // Once per block, before Process() or Write(). |pitch| in semitones; 0
  // turns the shimmer off (with a fade).
  void SetPitch(float pitch, size_t block_size) {
    float a = fabsf(pitch);
    wet_target_ = a < kShimmerWetStart ? 0.0f :
        a < kShimmerWetFull ?
            (a - kShimmerWetStart) / (kShimmerWetFull - kShimmerWetStart) :
            1.0f;

    if (wet_target_ > 0.0f) {
      float ratio = stmlib::SemitonesToRatio(pitch);
      if (wet_ == 0.0f) {
        // Starting from silence: nothing to crossfade from.
        ratio_old_ = ratio_new_ = ratio;
        pitch_new_ = pitch;
        xfade_ = 1.0f;
        ResetVoices();
        StartVoices();
      } else if (fabsf(pitch - pitch_new_) >= kShimmerStepThreshold) {
        // A TUNE step: crossfade from whichever ratio dominates now.
        if (xfade_ >= 0.5f) {
          ratio_old_ = ratio_new_;
        }
        ratio_new_ = ratio;
        pitch_new_ = pitch;
        xfade_ = 0.0f;
      } else {
        ratio_new_ = ratio;
        pitch_new_ = pitch;
        if (xfade_ >= 1.0f) {
          ratio_old_ = ratio;
        }
      }
    }
    // When turning off, the grains keep their last ratio while fading out.

    xfade_ += static_cast<float>(block_size) /
        (kShimmerTransitionTime * kShimmerSampleRate);
    if (xfade_ > 1.0f) {
      xfade_ = 1.0f;
    }
    UpdateFilters();
  }

  // True while the shimmer is audible or fading in or out. When false, call
  // Write() instead of Process() to keep the delay line filled.
  inline bool active() const {
    return wet_ > 0.0f || wet_target_ > 0.0f;
  }

  // Stores |x|, filtered and diffused.
  inline void Write(float x) {
    x = hp_.Process<stmlib::FILTER_MODE_HIGH_PASS>(x);
    x = lp_[0].Process<stmlib::FILTER_MODE_LOW_PASS>(x);
    x = lp_[1].Process<stmlib::FILTER_MODE_LOW_PASS>(x);
    x = Diffuse(x);
    if (++head_ >= static_cast<int32_t>(size_)) {
      head_ = 0;
    }
    int16_t sample = stmlib::Clip16(
        static_cast<int32_t>(x * kShimmerStoreScale));
    buffer_[head_] = sample;
    if (head_ < 3) {
      buffer_[size_ + head_] = sample;
    }
  }

  // Feeds the reverb from one frame (see Reverb::Process): returns the gain
  // for the unshifted input and the shifted signal, at the level of l + r.
  // The shifter works on the average of l and r (which keeps it within its
  // 16-bit line), hence the 2. The two voices are uncorrelated, so their sum
  // is scaled by 1 / sqrt(2) to keep the level of one. Direct and shifted
  // signals are uncorrelated too, so they are crossfaded at about constant
  // power.
  inline void Tick(const FloatFrame& in, float* direct_gain, float* feed) {
    float voice_1, voice_2, wet;
    Process(0.5f * (in.l + in.r), &voice_1, &voice_2, &wet);
    float shimmer_gain = 2.0f * 0.7071f * wet * (2.0f - wet);
    *direct_gain = 1.0f - wet * wet;
    *feed = shimmer_gain * (voice_1 + voice_2);
  }

  // Stores |x| and returns one shifted signal per voice, at the level of |x|,
  // plus the current wet amount (0 to 1, already smoothed).
  inline void Process(float x, float* voice_1, float* voice_2, float* wet) {
    Write(x);

    const float increment = 1.0f /
        (kShimmerTransitionTime * kShimmerSampleRate);
    if (wet_ < wet_target_) {
      wet_ += increment;
      if (wet_ > wet_target_) {
        wet_ = wet_target_;
      }
    } else if (wet_ > wet_target_) {
      wet_ -= increment;
      if (wet_ < wet_target_) {
        wet_ = wet_target_;
      }
    }
    *wet = wet_;
    const bool update_gain =
        (gain_counter_++ & (kShimmerGainUpdatePeriod - 1)) == 0;
    *voice_1 = ProcessVoice(&voices_[0], 0, update_gain);
    *voice_2 = ProcessVoice(&voices_[1], 1, update_gain);
  }

 private:
  struct Grain {
    bool active;
    float delay;      // samples behind the newest one
    float rate;       // change of |delay| per sample: 1 - ratio
    float phase;      // 0 to 1 through the grain
    float phase_increment;
  };

  struct Voice {
    Grain grains[kShimmerNumGrains];
    float countdown;  // samples until the next grain starts
    float selector;   // spreads the old / new ratio choices evenly
    float gain;       // 1 / sqrt(window power), ramped
    float gain_increment;
    uint32_t rng;
  };

  static inline float Random(Voice* v) {
    v->rng = v->rng * 1664525u + 1013904223u;
    return static_cast<float>(v->rng >> 8) * (1.0f / 16777216.0f);
  }

  // Random value in -1 to 1.
  static inline float RandomBipolar(Voice* v) {
    return 2.0f * Random(v) - 1.0f;
  }

  // Resets every field: Stretch and Oliverb use this memory too.
  void ResetVoices() {
    for (int32_t v = 0; v < kShimmerNumVoices; ++v) {
      for (int32_t g = 0; g < kShimmerNumGrains; ++g) {
        voices_[v].grains[g].active = false;
      }
      voices_[v].countdown = 0.0f;
      voices_[v].gain = 1.0f;
      voices_[v].gain_increment = 0.0f;
      voices_[v].selector = 0.5f * static_cast<float>(v);
      voices_[v].rng = 0x9e3779b9u * static_cast<uint32_t>(v + 1);
    }
  }

  // Starts each voice as if it had been running, with grains already part
  // way through, so the window power is steady from the first sample.
  void StartVoices() {
    for (int32_t v = 0; v < kShimmerNumVoices; ++v) {
      Voice* voice = &voices_[v];
      float length = 0.0f;
      for (int32_t g = 0; g < 3; ++g) {
        float phase = static_cast<float>(2 - g) / kShimmerOverlap +
            0.1f * Random(voice);
        length = StartGrain(voice, v, phase);
      }
      voice->countdown = length / kShimmerOverlap *
          (1.0f + kShimmerHopJitter * RandomBipolar(voice));
    }
  }

  // Returns the grain's length, or 0 if no slot was free.
  float StartGrain(Voice* voice, int32_t voice_index, float phase) {
    Grain* grain = NULL;
    for (int32_t g = 0; g < kShimmerNumGrains; ++g) {
      if (!voice->grains[g].active) {
        grain = &voice->grains[g];
        break;
      }
    }
    if (!grain) {
      return 0.0f;
    }

    // Takes the new ratio for a share |xfade_| of the grains.
    voice->selector += xfade_;
    float ratio = ratio_old_;
    if (voice->selector >= 1.0f) {
      voice->selector -= 1.0f;
      ratio = ratio_new_;
    }
    ratio *= 1.0f + kShimmerDetune * RandomBipolar(voice);
    const float rate = 1.0f - ratio;
    const float abs_rate = fabsf(rate) > 0.001f ? fabsf(rate) : 0.001f;

    // The read head travels |rate| * length samples through the line: keep
    // that within 90 % of the line.
    const float usable = static_cast<float>(size_) - 2.0f * kShimmerMargin;
    float length = kShimmerGrainSize[voice_index] *
        (1.0f + kShimmerLengthJitter * RandomBipolar(voice));
    const float max_length = 0.9f * usable / abs_rate;
    if (length > max_length) {
      length = max_length;
    }

    const float travel = fabsf(rate) * (1.0f - phase) * length;
    float slack = usable - travel;
    if (slack > kShimmerPositionSpread) {
      slack = kShimmerPositionSpread;
    }
    const float offset = Random(voice) * slack;
    // Speeding up (rate < 0): start far back and catch up towards the newest
    // sample. Slowing down: start near the newest sample and fall back.
    grain->delay = kShimmerMargin + offset + (rate < 0.0f ? travel : 0.0f);
    grain->rate = rate;
    grain->phase = phase;
    grain->phase_increment = 1.0f / length;
    grain->active = true;
    return length;
  }

  inline float ProcessVoice(
      Voice* voice, int32_t voice_index, bool update_gain) {
    voice->countdown -= 1.0f;
    if (voice->countdown <= 0.0f) {
      float length = StartGrain(voice, voice_index, 0.0f);
      voice->countdown = length == 0.0f ? 1.0f : length / kShimmerOverlap *
          (1.0f + kShimmerHopJitter * RandomBipolar(voice));
    }

    float sum = 0.0f;
    float power = 0.0f;
    for (int32_t g = 0; g < kShimmerNumGrains; ++g) {
      Grain* grain = &voice->grains[g];
      if (!grain->active) {
        continue;
      }
      float tri = grain->phase < 0.5f ?
          2.0f * grain->phase : 2.0f * (1.0f - grain->phase);
      float w = stmlib::Interpolate(lut_window, tri, LUT_WINDOW_SIZE - 1);
      sum += w * Read(grain->delay);
      if (update_gain) {
        power += w * w;
      }
      grain->delay += grain->rate;
      grain->phase += grain->phase_increment;
      if (grain->phase >= 1.0f) {
        grain->active = false;
      }
    }
    if (update_gain) {
      if (power < kShimmerPowerFloor) {
        power = kShimmerPowerFloor;
      }
      voice->gain_increment = (1.0f / sqrtf(power) - voice->gain) *
          (1.0f / static_cast<float>(kShimmerGainUpdatePeriod));
    }
    voice->gain += voice->gain_increment;
    return sum * voice->gain;
  }

  // 4-point Hermite read |delay| samples behind the newest sample.
  inline float Read(float delay) const {
    const int32_t delay_integral = static_cast<int32_t>(delay);
    const float t = delay - static_cast<float>(delay_integral);
    // Oldest of the 4 samples; the other 3 follow it (guard samples cover
    // the end of the line).
    int32_t i = head_ - delay_integral - 2;
    if (i < 0) {
      i += static_cast<int32_t>(size_);
    }
    const int16_t* p = &buffer_[i];
    const float scale = 1.0f / kShimmerStoreScale;
    const float x2 = static_cast<float>(p[0]) * scale;
    const float x1 = static_cast<float>(p[1]) * scale;
    const float x0 = static_cast<float>(p[2]) * scale;
    const float xm1 = static_cast<float>(p[3]) * scale;
    const float c = (x1 - xm1) * 0.5f;
    const float v = x0 - x1;
    const float w = c + v;
    const float a = w + v + (x2 - x0) * 0.5f;
    const float b_neg = w + a;
    return (((a * t) - b_neg) * t + c) * t + x0;
  }

  // 4 allpasses in series, sharing one line (as in FxEngine).
  inline float Diffuse(float x) {
    const float scale = 1.0f / kShimmerDiffuserScale;
    const int32_t mask = kShimmerDiffuserSize - 1;
    diffuser_head_ = (diffuser_head_ - 1) & mask;
    int32_t base = 0;
    for (int32_t i = 0; i < kShimmerNumDiffusers; ++i) {
      const int32_t length = kShimmerDiffuserLength[i];
      float d = static_cast<float>(
          diffuser_[(diffuser_head_ + base + length) & mask]) * scale;
      float v = x + kShimmerDiffusion * d;
      diffuser_[(diffuser_head_ + base) & mask] = stmlib::Clip16(
          static_cast<int32_t>(v * kShimmerDiffuserScale));
      x = d - kShimmerDiffusion * v;
      base += length + 1;
    }
    return x;
  }

  void UpdateFilters() {
    float ratio = ratio_old_ > ratio_new_ ? ratio_old_ : ratio_new_;
    ratio *= 1.0f + kShimmerDetune;
    float cutoff = kShimmerLowPassMax;
    if (ratio > 1.0f) {
      cutoff = kShimmerLowPassAt2x * 2.0f / ratio;
      if (cutoff > kShimmerLowPassMax) {
        cutoff = kShimmerLowPassMax;
      }
    }
    // 4-pole Butterworth low-pass, 2-pole Butterworth high-pass.
    lp_[0].set_f_q<stmlib::FREQUENCY_ACCURATE>(
        cutoff / kShimmerSampleRate, 0.5412f);
    lp_[1].set_f_q<stmlib::FREQUENCY_ACCURATE>(
        cutoff / kShimmerSampleRate, 1.3066f);
    hp_.set_f_q<stmlib::FREQUENCY_ACCURATE>(
        kShimmerHighPass / kShimmerSampleRate, 0.7071f);
  }

  Voice* voices_;
  int16_t* buffer_;
  int16_t* diffuser_;
  int32_t diffuser_head_;
  size_t size_;
  int32_t head_;
  uint32_t gain_counter_;

  stmlib::Svf hp_;
  stmlib::Svf lp_[2];

  float ratio_old_;
  float ratio_new_;
  float pitch_new_;
  float xfade_;
  float wet_;
  float wet_target_;

  DISALLOW_COPY_AND_ASSIGN(ShimmerShifter);
};

}  // namespace clouds

#endif  // CLOUDS_DSP_FX_SHIMMER_SHIFTER_H_
