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
// 4. Stores the delay line at half the sample rate. The pre-filter's 6 kHz
//    low-pass already keeps the input mostly below the line's 8 kHz limit,
//    and the line then holds twice the time, so
//    the grains can be twice as long (150 to 180 ms): their level wobble is
//    slower, heard as a swell rather than as grain. Longer grains replay
//    each attack over a longer time, though. Shifting down, a low-pass after
//    the grains removes the images that reading a 16 kHz line slowly leaves
//    (see kShimmerImageLowPass).
//
// The result goes into the reverb's input, before its diffusers, which smear
// it again. Each grain replays an attack once: without the diffusion before
// and after shifting, those copies came out as a fast series of echoes.
//
// The shifter can take its signal from two places (set_feed()):
// - SHIMMER_FEED_INPUT: the reverb's input, as above. Each note is shifted
//   once, and the reverb only hears the shifted signal.
// - SHIMMER_FEED_TAIL: the reverb's output, fed back into its input with the
//   unshifted input ("Eno / Lanois" shimmer). Each pass through the reverb
//   climbs (or falls) by TUNE again, so the octaves bloom one after the
//   other; the pre-filter and the reverb's damping fade the higher ones. The
//   gain of that loop is set by set_reverb_time() and by each grain's
//   interval.
//
// TUNE moves smoothly between its steps as the knob turns (SetPitch() takes
// the step below the knob and how far the knob is towards the next one):
// - Between two shifted steps (such as +12 and +24), that share of the new
//   grains (spread evenly, not at random) take the upper ratio, so the two
//   octaves crossfade at constant power. Each grain keeps the ratio it
//   started with.
// - Between 0 and +-12, the shimmer's level follows the knob instead.
// The level follows the knob through a short slew (kShimmerSlewTime), so a
// fast turn still fades; the share needs none, as it only applies to grains
// that start after it changes.

#ifndef CLOUDS_DSP_FX_SHIMMER_SHIFTER_H_
#define CLOUDS_DSP_FX_SHIMMER_SHIFTER_H_

#include "stmlib/stmlib.h"

#include <cmath>
#include <cstring>

#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/filter.h"
#include "stmlib/dsp/units.h"

#include "clouds/dsp/frame.h"
#include "clouds/resources.h"

namespace clouds {

const float kShimmerSampleRate = 32000.0f;

// Longest delay line used (384 ms: the line is at half the sample rate). The
// grain state, the allpasses and the line live in the correlator's memory
// plus the free workspace after it (12416 bytes in stereo, see
// GranularProcessor::Prepare), not in the always-allocated RAM, which is
// nearly full. In stereo that leaves 4993 samples (312 ms) for the line:
// (12416 bytes - the voices - the low-pass against the images) / 2, less the
// allpasses and 3 guard samples.
const size_t kShimmerMaxBufferSize = 6144;

// The line is 16-bit and stores half the input level, so inputs up to +-2
// don't clip.
const float kShimmerStoreScale = 16384.0f;

// Samples (at 32 kHz) kept clear of both ends of the delay line by the
// Hermite reads.
const float kShimmerMargin = 4.0f;

const int32_t kShimmerNumVoices = 2;
const int32_t kShimmerNumGrains = 6;  // slots per voice; about 4 overlap

// Mean grain length per voice, in samples at 32 kHz (150 and 181 ms).
// Different lengths keep the two voices from falling into step.
const float kShimmerGrainSize[kShimmerNumVoices] = { 4800.0f, 5800.0f };
const float kShimmerOverlap = 4.0f;
const float kShimmerLengthJitter = 0.3f;  // +-30 %
const float kShimmerHopJitter = 0.3f;     // +-30 %
// A grain starts up to this many samples (12.5 ms) further back than needed.
// More spreads each attack's copies over a longer time, which sounds like
// echoes.
const float kShimmerPositionSpread = 400.0f;
// Random detune of each grain: 2^(4/1200) - 1, i.e. up to +-4 cents. When
// fed from the reverb's output the detune adds up on every pass, so it is
// smaller there (+-3 cents).
const float kShimmerDetune = 0.00231f;
const float kShimmerTailDetune = 0.00173f;
// The reverb's output can be much louder than its input (up to about 8 times
// at the longest decay): fed from it, the shifter hears it at this level,
// soft-limited only well above that.
const float kShimmerTailLevel = 0.125f;
// Fed from the output, each pass down sustains longer (the reverb damps the
// highs, not the lows) and two octaves up are fainter (pre-filter, damping):
// feedback gain against the interval, so that each pass comes back about
// 6 dB below the one before on average (worst case about -2 dB, measured on
// sustained tones). Each grain takes the gain of its own ratio, so a blend
// of two intervals stays as safe as each of them.
// At +12 the feedback gain is kShimmerTailFeedback * sqrt(1 - t^4), t being
// the reverb's time setting: the longer the reverb rings, the louder its
// output for the same input (about 9 dB more at the longest decay), and t^4
// follows that closely enough.
const float kShimmerTailFeedback = 0.81f;
enum ShimmerInterval {
  SHIMMER_INTERVAL_OCTAVE,  // +11 to +13 semitones
  SHIMMER_INTERVAL_UP_2,    // above +18 semitones
  SHIMMER_INTERVAL_DOWN,    // below 0
  // Other intervals (only with V/OCT): smaller steps stay closer to the
  // reverb's loudest frequencies.
  SHIMMER_INTERVAL_OTHER,
  SHIMMER_INTERVAL_LAST
};
const float kShimmerTailGain[SHIMMER_INTERVAL_LAST] = {
  1.0f, 1.6f, 0.45f, 0.75f
};
// The octaves add to the reverb's output (about 3.5 dB at +12, 4.5 dB at
// +24, measured on a chord with noise), so the unshifted input is turned
// down by as much, which turns the whole tail down with it. Between two
// intervals it is blended by the share of grains, and smoothed over
// kShimmerTailGainTime seconds.
const float kShimmerTailDirect[SHIMMER_INTERVAL_LAST] = {
  0.68f, 0.58f, 0.95f, 0.8f
};
const float kShimmerTailGainTime = 0.2f;
// Below this window power the output is not boosted any further.
const float kShimmerPowerFloor = 0.35f;
// The normalisation gain is recomputed every this many samples (power of 2)
// and ramped in between: the windows change slowly, and a square root and a
// division cost about 30 cycles.
const uint32_t kShimmerGainUpdatePeriod = 8;

// The shimmer's level follows SetPitch() at most this fast: a full swing in
// this time (seconds). The TUNE knob reading is smoothed over about 0.1 s
// before that.
const float kShimmerSlewTime = 0.1f;

// Wet amount against |pitch|: 0 below 0.3 semitone, 1 above 0.7 semitone.
// Only V/OCT gives pitches in between.
const float kShimmerWetStart = 0.3f;
const float kShimmerWetFull = 0.7f;

// Pre-filter: 2-pole high-pass, and a 4-pole low-pass at kShimmerLowPass,
// which keeps the input to the half-rate line mostly below its 8 kHz limit.
// Above +12 it is lowered by 2 / ratio, so the shifted signal stays as far
// below 16 kHz as at +12.
const float kShimmerHighPass = 200.0f;
const float kShimmerLowPass = 6000.0f;
// Between two ratios, the low-pass reaches the upper ratio's cutoff once this
// share of the grains take it (see UpdateFilters()).
const float kShimmerFilterShare = 0.35f;

// Shifting down, the grains read the half-rate line slower than it was
// written, and the 4-point reads leave images of its spectrum mirrored about
// 8 kHz, which land at (16 kHz - f) * ratio. A 4-pole low-pass on the
// voices' sum, at kShimmerImageLowPass * ratio, lies between the shifted
// band (up to 6 kHz * ratio) and the images (from 10 kHz * ratio). Shifting
// up, the images fold back (above 16 kHz) onto the shifted band itself, so
// it is used only for ratios below 1; it follows the ratio in use like the
// pre-filter (see UpdateFilters()).
const float kShimmerImageLowPass = 7000.0f;
// It fades in and out over this time (seconds) when the ratio crosses 1,
// which V/OCT can do with the shimmer at full level.
const float kShimmerImageFadeTime = 0.005f;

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

enum ShimmerFeed {
  SHIMMER_FEED_INPUT,
  SHIMMER_FEED_TAIL,
  SHIMMER_FEED_LAST
};

class ShimmerShifter {
 public:
  ShimmerShifter() { }
  ~ShimmerShifter() { }

  // |memory| (4-byte aligned, |memory_size| bytes) holds the grain state,
  // the allpasses and the delay line.
  // set_feed() must have been called once before.
  void Init(void* memory, size_t memory_size) {
    feedback_gain_ = 0.0f;
    tail_direct_ = kShimmerTailDirect[SHIMMER_INTERVAL_OCTAVE];
    // The voices, the low-pass against the images (see image_filter()), the
    // allpasses' line (see diffuser()), then the delay line (see line()).
    // The delay line has 3 guard samples at the end that repeat the first 3,
    // so a 4-point read never wraps in the middle.
    voices_ = static_cast<Voice*>(memory);
    size_t size = (memory_size - sizeof(Voice) * kShimmerNumVoices -
        sizeof(ImageFilter)) / sizeof(int16_t) - 3 - kShimmerDiffuserSize;
    size_ = size < kShimmerMaxBufferSize ? size : kShimmerMaxBufferSize;
    // 2-pole Butterworth high-pass. The low-passes follow the ratio (see
    // UpdateFilters()); Clear() sets them and every filter's state.
    hp_.set_f_q<stmlib::FREQUENCY_ACCURATE>(
        kShimmerHighPass / kShimmerSampleRate, 0.7071f);
    Clear();
  }

  void Clear() {
    ClearLines();
    diffuser_head_ = 0;
    head_ = 0;
    stored_now_ = false;
    gain_counter_ = 0;
    ratio_low_ = 1.0f;
    share_ = 0.0f;
    wet_ = wet_target_ = 0.0f;
    active_ = false;
    feed_ = pending_feed_;
    ResetVoices();
    UpdateFilters();
  }

  // Once per block, before the reverb calls Tick(). |pitch| (semitones) is
  // the TUNE step below the knob, and |blend| (0 to 1) how far the knob is
  // towards the step 12 semitones above it. 0 semitones means no shimmer:
  // it fades in or out between 0 and +-12.
  void SetPitch(float pitch, float blend, size_t block_size) {
    const float wet_low = WetAmount(pitch);
    const float wet_high = WetAmount(pitch + 12.0f);
    const float wet = stmlib::Crossfade(wet_low, wet_high, blend);
    wet_target_ = wet;
    if (pending_feed_ != feed_) {
      // Fade out, switch, fade back in: the two feeds hear different
      // signals, and the input feed also turns the unshifted input down.
      // The line holds the other feed's signal, at another level.
      if (wet_ == 0.0f) {
        feed_ = pending_feed_;
        ClearLines();
      } else {
        wet_target_ = 0.0f;
      }
    }

    if (wet_target_ > 0.0f) {
      // Share of the grains at the upper ratio: a step without shimmer (0)
      // gets none, so it is heard as a lower level, not as unshifted grains.
      // Not slewed: at a step, (low, share 1) turns into (high, share 0),
      // which must stay the same ratio.
      share_ = blend * wet_high / wet;
      ratio_low_ = stmlib::SemitonesToRatio(pitch);
      if (wet_ == 0.0f) {
        // Starting from silence: drops grains left at an old ratio, and
        // starts the voices part way through, at a steady level.
        ResetVoices();
        StartVoices();
      }
    }
    // When turning off, the ratio and the share stay while fading out.

    const float direct = stmlib::Crossfade(
        kShimmerTailDirect[Interval(ratio_low_)],
        kShimmerTailDirect[Interval(2.0f * ratio_low_)],
        share_);
    ONE_POLE(tail_direct_, direct, static_cast<float>(block_size) *
        (1.0f / (kShimmerTailGainTime * kShimmerSampleRate)));
    UpdateFilters();
    // For the whole block: the shimmer is audible or fading in or out.
    active_ = wet_ > 0.0f || wet_target_ > 0.0f;
  }

  // Takes effect after a fade out (see SetPitch()).
  inline void set_feed(ShimmerFeed feed) {
    pending_feed_ = feed;
  }

  // The feed last set (in use once the fade is over).
  inline ShimmerFeed feed() const {
    return pending_feed_;
  }

  // SHIMMER_FEED_TAIL only: the reverb's time setting (Reverb::set_time()),
  // which sets the gain from the shifter's output back into the reverb's
  // input. Once per block.
  inline void set_reverb_time(float t) {
    float t2 = t * t;
    feedback_gain_ = kShimmerTailFeedback * sqrtf(1.0f - t2 * t2);
  }

  // Feeds the reverb from one frame (see Reverb::Process): returns the gain
  // for the unshifted input and the shifted signal, at the level of l + r.
  // |tail| is the reverb's output (l + r) one sample earlier.
  inline void Tick(
      const FloatFrame& in, float tail, float* direct_gain, float* shifted) {
    if (!active_) {
      // Keeps the delay line filled, so the shimmer starts cleanly. Fed
      // from the reverb's output it starts from silence instead.
      Write(feed_ == SHIMMER_FEED_INPUT ? 0.5f * (in.l + in.r) : 0.0f);
      *direct_gain = 1.0f;
      *shifted = 0.0f;
    } else if (feed_ == SHIMMER_FEED_INPUT) {
      // The shifter works on the average of l and r (which keeps it within
      // its 16-bit line), hence the 2. The two voices are uncorrelated, so
      // their sum is scaled by 1 / sqrt(2) to keep the level of one. Direct
      // and shifted signals are uncorrelated too, so they are crossfaded at
      // about constant power.
      const float voices = Process(0.5f * (in.l + in.r));
      // Squared, so that the shimmer comes in gradually as TUNE leaves 0:
      // about -15 dB a third of the way through the knob's ramp, -7 dB half
      // way. Fed from the output it is not: each pass is scaled again, so
      // the octaves come in gradually anyway (the nth one as wet^n).
      const float wet = wet_ * wet_;
      *direct_gain = 1.0f - wet * wet;
      *shifted = 2.0f * 0.7071f * wet * (2.0f - wet) * voices;
    } else {
      // The shifter works on the tail (scaled by kShimmerTailLevel and
      // soft-limited, so a loud tail cannot clip the line), and the
      // unshifted input stays in, turned down by what the octaves add. The
      // grains carry their interval's feedback gain (see StartGrain()).
      const float voices = Process(
          2.0f * stmlib::SoftClip(0.5f * kShimmerTailLevel * tail));
      *direct_gain = 1.0f - (1.0f - tail_direct_) * wet_;
      *shifted = feedback_gain_ * (1.0f / kShimmerTailLevel) * wet_ * voices;
    }
  }

 private:
  struct Grain {
    bool active;
    float delay;      // samples (at 32 kHz) behind the current one
    float rate;       // change of |delay| per sample: 1 - ratio
    float phase;      // 0 to 1 through the grain
    float phase_increment;
    float gain;       // feedback gain of its interval (SHIMMER_FEED_TAIL)
  };

  struct Voice {
    Grain grains[kShimmerNumGrains];
    float countdown;  // samples until the next grain starts
    float selector;   // spreads the low / high ratio choices evenly
    float gain;       // 1 / sqrt(window power), ramped
    float gain_increment;
    uint32_t rng;
  };

  // The low-pass against the images (see kShimmerImageLowPass).
  // 4-pole Butterworth low-pass: two 2-pole stages, same cutoff, two Qs.
  struct LowPass4 {
    stmlib::Svf stage[2];

    void set_f(float f) {
      stage[0].set_f_q<stmlib::FREQUENCY_ACCURATE>(f, 0.5412f);
      stage[1].set_g_q(stage[0].g(), 1.3066f);
    }
    void Reset() {
      stage[0].Reset();
      stage[1].Reset();
    }
    float Process(float x) {
      x = stage[0].Process<stmlib::FILTER_MODE_LOW_PASS>(x);
      return stage[1].Process<stmlib::FILTER_MODE_LOW_PASS>(x);
    }
  };

  struct ImageFilter {
    LowPass4 lp;
    float mix;          // 0 (bypassed) to 1, fades towards |on|
    bool on;            // the ratio in use is below 1
  };

  static inline float Random(Voice* v) {
    v->rng = v->rng * 1664525u + 1013904223u;
    return static_cast<float>(v->rng >> 8) * (1.0f / 16777216.0f);
  }

  // Random value in -1 to 1.
  static inline float RandomBipolar(Voice* v) {
    return 2.0f * Random(v) - 1.0f;
  }

  // 0 to 1 against the shift in semitones.
  static float WetAmount(float pitch) {
    const float a = fabsf(pitch);
    return a < kShimmerWetStart ? 0.0f :
        a < kShimmerWetFull ?
            (a - kShimmerWetStart) / (kShimmerWetFull - kShimmerWetStart) :
            1.0f;
  }

  // SHIMMER_FEED_TAIL: which feedback gain and unshifted input level a ratio
  // takes.
  static ShimmerInterval Interval(float ratio) {
    return ratio < 1.0f ? SHIMMER_INTERVAL_DOWN :
        ratio > 2.83f ? SHIMMER_INTERVAL_UP_2 :  // above +18 semitones
        ratio > 1.888f && ratio < 2.119f ?       // +11 to +13
            SHIMMER_INTERVAL_OCTAVE : SHIMMER_INTERVAL_OTHER;
  }

  // The low-pass against the images, right after the voices (out of the
  // always-allocated RAM, like them).
  inline ImageFilter* image_filter() const {
    return reinterpret_cast<ImageFilter*>(voices_ + kShimmerNumVoices);
  }

  // The allpasses' line, right after the low-pass against the images.
  inline int16_t* diffuser() const {
    return reinterpret_cast<int16_t*>(image_filter() + 1);
  }

  // The delay line, right after the allpasses' line.
  inline int16_t* line() const {
    return diffuser() + kShimmerDiffuserSize;
  }

  // Silences the allpasses, the delay line, the pre-filter and the low-pass
  // against the images.
  void ClearLines() {
    memset(diffuser(), 0,
           (kShimmerDiffuserSize + size_ + 3) * sizeof(int16_t));
    hp_.Reset();
    lp_.Reset();
    image_filter()->lp.Reset();
    image_filter()->mix = 0.0f;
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
    const int32_t overlap = static_cast<int32_t>(kShimmerOverlap);
    for (int32_t v = 0; v < kShimmerNumVoices; ++v) {
      Voice* voice = &voices_[v];
      float length = 0.0f;
      for (int32_t g = 0; g < overlap; ++g) {
        float phase = static_cast<float>(overlap - 1 - g) / kShimmerOverlap +
            0.1f * Random(voice);
        length = StartGrain(v, phase);
      }
      voice->countdown = length / kShimmerOverlap *
          (1.0f + kShimmerHopJitter * RandomBipolar(voice));
    }
  }

  // Returns the grain's length, or 0 if no slot was free.
  float StartGrain(int32_t voice_index, float phase) {
    Voice* voice = &voices_[voice_index];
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

    // Takes the upper ratio for a share |share_| of the grains.
    voice->selector += share_;
    float ratio = ratio_low_;
    if (voice->selector >= 1.0f) {
      voice->selector -= 1.0f;
      ratio *= 2.0f;
    }
    float detune;
    if (feed_ == SHIMMER_FEED_INPUT) {
      grain->gain = 1.0f;
      detune = kShimmerDetune;
    } else {
      grain->gain = kShimmerTailGain[Interval(ratio)];
      detune = kShimmerTailDetune;
    }
    ratio *= 1.0f + detune * RandomBipolar(voice);
    const float rate = 1.0f - ratio;
    const float abs_rate = fabsf(rate) > 0.001f ? fabsf(rate) : 0.001f;

    // The read head travels |rate| * length samples through the line: keep
    // that within 90 % of the line. In samples at 32 kHz, the line holds
    // twice its size; Read() needs the margin at both ends, plus 4 at the
    // old end (it reads half a line sample further back between writes).
    const float usable = 2.0f * static_cast<float>(size_) -
        2.0f * kShimmerMargin - 4.0f;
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

  // Stores |x| and returns the two voices' shifted signals, added, at the
  // level of |x|.
  inline float Process(float x) {
    Write(x);
    SLEW(wet_, wet_target_, 1.0f / (kShimmerSlewTime * kShimmerSampleRate));
    const bool update_gain =
        (gain_counter_++ & (kShimmerGainUpdatePeriod - 1)) == 0;
    // Where the grains read this sample, looked up once (see Read()).
    const float age = stored_now_ ? 0.0f : 1.0f;
    const int32_t head = head_;
    const float voice_1 = ProcessVoice(0, update_gain, age, head);
    float sum = voice_1 + ProcessVoice(1, update_gain, age, head);
    ImageFilter* image_filter = this->image_filter();
    if (image_filter->on || image_filter->mix > 0.0f) {
      const float filtered = image_filter->lp.Process(sum);
      SLEW(image_filter->mix, image_filter->on ? 1.0f : 0.0f,
           1.0f / (kShimmerImageFadeTime * kShimmerSampleRate));
      sum += image_filter->mix * (filtered - sum);
    }
    return sum;
  }

  // Stores |x|, filtered and diffused, every other sample: the line is at
  // half the sample rate (the low-pass keeps the input mostly below its
  // 8 kHz limit).
  inline void Write(float x) {
    x = hp_.Process<stmlib::FILTER_MODE_HIGH_PASS>(x);
    x = lp_.Process(x);
    x = Diffuse(x);
    stored_now_ = !stored_now_;
    if (!stored_now_) {
      return;
    }
    if (++head_ >= static_cast<int32_t>(size_)) {
      head_ = 0;
    }
    int16_t sample = stmlib::Clip16(
        static_cast<int32_t>(x * kShimmerStoreScale));
    int16_t* line = this->line();
    line[head_] = sample;
    if (head_ < 3) {
      line[size_ + head_] = sample;
    }
  }

  inline float ProcessVoice(int32_t voice_index, bool update_gain,
                           float age, int32_t head) {
    Voice* voice = &voices_[voice_index];
    voice->countdown -= 1.0f;
    if (voice->countdown <= 0.0f) {
      float length = StartGrain(voice_index, 0.0f);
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
      // Hann window, read from its rising half (the table).
      float half = grain->phase < 0.5f ? grain->phase : 1.0f - grain->phase;
      // At phase 0.5 exactly, the index would be one entry past the table.
      if (half > 0.49999997f) {
        half = 0.49999997f;
      }
      float w = stmlib::Interpolate(
          lut_window, half, 2.0f * (LUT_WINDOW_SIZE - 1));
      sum += w * grain->gain * Read(grain->delay, age, head);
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
    return sum * voice->gain * (1.0f / kShimmerStoreScale);
  }

  // 4-point Hermite read |delay| samples (at 32 kHz) behind the current one,
  // in the line's units (kShimmerStoreScale times the level): ProcessVoice()
  // scales the sum of the grains once.
  // |head| is the newest stored sample, which is |age| 32 kHz samples old:
  // 1 when this sample was not stored, else 0.
  inline float Read(float delay, float age, int32_t head) const {
    // In line samples behind the newest one.
    delay = 0.5f * (delay - age);
    MAKE_INTEGRAL_FRACTIONAL(delay)
    const float t = delay_fractional;
    // Oldest of the 4 samples; the other 3 follow it (guard samples cover
    // the end of the line).
    int32_t i = head - delay_integral - 2;
    if (i < 0) {
      i += static_cast<int32_t>(size_);
    }
    const int16_t* p = &line()[i];
    const float x2 = static_cast<float>(p[0]);
    const float x1 = static_cast<float>(p[1]);
    const float x0 = static_cast<float>(p[2]);
    const float xm1 = static_cast<float>(p[3]);
    const float c = (x1 - xm1) * 0.5f;
    const float v = x0 - x1;
    const float w = c + v;
    const float a = w + v + (x2 - x0) * 0.5f;
    const float b_neg = w + a;
    return (((a * t) - b_neg) * t + c) * t + x0;
  }

  // 4 allpasses in series, sharing one line (as in FxEngine).
  inline float Diffuse(float x) {
    int16_t* diffuser = this->diffuser();
    const float scale = 1.0f / kShimmerDiffuserScale;
    const int32_t mask = kShimmerDiffuserSize - 1;
    diffuser_head_ = (diffuser_head_ - 1) & mask;
    int32_t base = 0;
    for (int32_t i = 0; i < kShimmerNumDiffusers; ++i) {
      const int32_t length = kShimmerDiffuserLength[i];
      float d = static_cast<float>(
          diffuser[(diffuser_head_ + base + length) & mask]) * scale;
      float v = x + kShimmerDiffusion * d;
      diffuser[(diffuser_head_ + base) & mask] = stmlib::Clip16(
          static_cast<int32_t>(v * kShimmerDiffuserScale));
      x = d - kShimmerDiffusion * v;
      base += length + 1;
    }
    return x;
  }

  // The low-pass suits the ratio in use. Between two ratios it moves (in
  // octaves) from the lower ratio's to the upper one's over the first
  // kShimmerFilterShare of the share: rather than dulling the grains at the
  // lower ratio as soon as the first ones take the upper one, it lets those
  // few alias a little, no more than at the upper ratio alone.
  void UpdateFilters() {
    const float octaves = share_ * (1.0f / kShimmerFilterShare);
    float ratio = share_ <= 0.0f ? ratio_low_ :
        octaves >= 1.0f ? 2.0f * ratio_low_ :
        ratio_low_ * stmlib::SemitonesToRatio(12.0f * octaves);
    ratio *= 1.0f + kShimmerDetune;
    const float cutoff = ratio > 2.0f
        ? kShimmerLowPass * 2.0f / ratio
        : kShimmerLowPass;
    lp_.set_f(cutoff / kShimmerSampleRate);

    // Shifting down, the low-pass against the images too. It starts from
    // rest when it was fully faded out (and so not running).
    ImageFilter* image_filter = this->image_filter();
    const bool on = ratio < 1.0f;
    if (on) {
      if (image_filter->mix == 0.0f) {
        image_filter->lp.Reset();
      }
      image_filter->lp.set_f(
          kShimmerImageLowPass * ratio / kShimmerSampleRate);
    }
    image_filter->on = on;
  }

  Voice* voices_;
  int32_t diffuser_head_;
  size_t size_;
  int32_t head_;
  uint32_t gain_counter_;

  stmlib::Svf hp_;
  LowPass4 lp_;

  float ratio_low_;  // the upper ratio is one octave above
  float share_;      // of the new grains at the upper ratio
  float wet_;
  float wet_target_;

  ShimmerFeed feed_;
  ShimmerFeed pending_feed_;
  bool active_;  // set by SetPitch() for the block
  bool stored_now_;  // Write() stored this sample (every other one)
  float feedback_gain_;
  float tail_direct_;

  DISALLOW_COPY_AND_ASSIGN(ShimmerShifter);
};

}  // namespace clouds

#endif  // CLOUDS_DSP_FX_SHIMMER_SHIFTER_H_
