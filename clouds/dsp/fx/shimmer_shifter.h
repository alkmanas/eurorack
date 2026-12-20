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
//    and the line then holds twice the time, so the grains can be twice as
//    long (150 to 180 ms): their level wobble is slower, heard as a swell
//    rather than as grain. Longer grains replay each attack over a longer
//    time, though.
//
// Shifting down is different. Grains that start at random points do not line
// up, which spreads every note over about 9 Hz whatever its pitch: a tenth
// of a semitone at 1760 Hz, but 1.4 semitones at 110 Hz and 2.7 at 55 Hz.
// So below a ratio of 1 "down voices" replace the cloud:
// 1. Each has only two heads, which take turns every 125 ms and cross over
//    all that time. Before each turn, a search through the last 180 ms or so
//    finds where the stored signal best matches what the other head is about
//    to play, and the next head starts there (as in WSOLA). The two then add
//    up in phase, and a steady note stays steady. The search is spread over
//    50 ms of blocks (see SearchStep()).
// 2. There is one voice per octave. At -24 the -12 voice stays on quietly:
//    two octaves down a chord is hard to make out with any method.
// 3. The allpasses are bypassed, since nothing needs blurring.
// 4. A low-pass per voice removes the images that reading a 16 kHz line
//    slowly leaves (see kShimmerImageLowPass), and a low cut on their sum
//    keeps the lowest octaves from piling up in the reverb.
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
//   started with. Shifting down, the two down voices crossfade instead.
// - Between 0 and +-12, the shimmer's level follows the knob instead. The
//   cloud and the down voices share their memory, so they never run
//   together: with V/OCT, a step below 0 and one above it meet at silence
//   somewhere between them, as -12 and +12 do at 0.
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

// Down voices. Times are in samples at 32 kHz, and the lengths searched and
// compared in samples of the (half-rate) line.
// Time from one splice to the next, and length of the crossfade: 125 ms. A
// head plays for two of them. A whole number of 32-sample blocks.
const int32_t kShimmerDownHop = 4000;
// The second voice splices this long after the first one (62 blocks), so
// their searches do not overlap.
const int32_t kShimmerDownStagger = 1984;
// The search starts this long before the splice, and spends the last
// kShimmerRefineTime refining its result.
const int32_t kShimmerSearchTime = 1600;
const int32_t kShimmerRefineTime = 128;
// Length compared (48 ms), and widest range of start points searched.
const int32_t kShimmerMatchSize = 768;
const int32_t kShimmerSearchRange = 2216;
const int32_t kShimmerSearchStep = 4;
const int32_t kShimmerCoarseStride = 8;
const int32_t kShimmerRefineStride = 2;
const int32_t kShimmerRefinePerBlock = 3;
// Line samples kept clear of both ends of the line by the heads.
const int32_t kShimmerDownMargin = 8;
// Start points are at least kShimmerMatchSize old at the splice, so that all
// of what is compared is stored, plus this much as they are compared before.
const int32_t kShimmerSearchLead = 96;

// Level of a down voice at -12, where 1 is one of the cloud's two voices. Two
// of those add up to 1.41, as uncorrelated signals, so this is 3 dB less. At
// -24 it is twice that, 3 dB more, as the reverb returns less there.
const float kShimmerDownLevel = 1.0f;
const float kShimmerDownMaxLevel = 2.0f;
// Level of the -12 voice at -24, relative to the -24 one. It comes in below
// -15 semitones and is complete from -21.
const float kShimmerDownCopy = 0.4f;
const float kShimmerDownCopyStart = -15.0f;
const float kShimmerDownCopyRange = 6.0f;
// Low cut on the down voices' sum, 2-pole: 200 Hz at -12, 100 Hz at -24. Fed
// from the reverb's output it acts again on every pass.
const float kShimmerLowCut = 400.0f;  // times the ratio
const float kShimmerLowCutMin = 100.0f;
const float kShimmerLowCutMax = 200.0f;

// The down voices read the half-rate line slower than it was written, and
// the 4-point reads leave images of its spectrum mirrored about 8 kHz, which
// land at (16 kHz - f) * ratio. A 4-pole low-pass on each voice, at
// kShimmerImageLowPass * ratio, lies between the shifted band (up to 6 kHz *
// ratio) and the images (from 10 kHz * ratio). Shifting up, the images fold
// back (above 16 kHz) onto the shifted band itself, so the cloud has none.
const float kShimmerImageLowPass = 7000.0f;

// Allpasses after the pre-filter (for the cloud only), in one line of
// kShimmerDiffuserSize samples, like the reverb's input diffusers.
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

  // |memory| (4-byte aligned, |memory_size| bytes) holds the state of the
  // cloud or of the down voices, the allpasses and the delay line.
  // set_feed() must have been called once before.
  void Init(void* memory, size_t memory_size) {
    feedback_gain_ = 0.0f;
    tail_direct_ = kShimmerTailDirect[SHIMMER_INTERVAL_OCTAVE];
    // The voices (see also down()), the allpasses' line (see diffuser()),
    // then the delay line (see line()). The delay line has 3 guard samples
    // at the end that repeat the first 3, so a 4-point read never wraps in
    // the middle.
    STATIC_ASSERT(sizeof(Voice) * kShimmerNumVoices <= kStateSize, cloud_fits);
    STATIC_ASSERT(sizeof(DownState) <= kStateSize, down_voices_fit);
    voices_ = static_cast<Voice*>(memory);
    size_t size = (memory_size - kStateSize) / sizeof(int16_t) - 3 -
        kShimmerDiffuserSize;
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
    down_ = false;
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
    float wet = stmlib::Crossfade(wet_low, wet_high, blend);
    // Share of the upper step: a step without shimmer (0) gets none, so it is
    // heard as a lower level, not as an unshifted signal. Not slewed for the
    // cloud: at a step, (low, share 1) turns into (high, share 0), which must
    // stay the same ratio.
    float share = wet > 0.0f ? blend * wet_high / wet : 0.0f;
    bool down = pitch < 0.0f;
    if (down && pitch + 12.0f > 0.0f) {
      // One step down and one up (with V/OCT, or next to 0): the down voice
      // fades out, then the cloud fades in.
      // Just above -12, the step above is too close to 0 to have any shimmer:
      // the split is 1, which leaves nothing to the cloud.
      const float split = wet_low / (wet_low + wet_high);
      down = blend < split || split >= 1.0f;
      share = down ? 0.0f : 1.0f;
      wet = down
          ? wet_low * (1.0f - blend / split)
          : wet_high * (blend - split) / (1.0f - split);
    }
    wet_target_ = wet;
    if (pending_feed_ != feed_ || (wet > 0.0f && down != down_)) {
      // Fade out, switch, fade back in: the two feeds hear different
      // signals, and the input feed also turns the unshifted input down.
      // The line holds the other feed's signal, at another level. The cloud
      // and the down voices share their memory, and only the cloud's line
      // goes through the allpasses.
      if (wet_ == 0.0f) {
        feed_ = pending_feed_;
        down_ = wet > 0.0f ? down : down_;
        ClearLines();
      } else {
        wet_target_ = 0.0f;
      }
    }

    if (wet_target_ > 0.0f) {
      share_ = share;
      ratio_low_ = stmlib::SemitonesToRatio(pitch);
      // Starting from silence: drops grains left at an old ratio, and starts
      // the voices part way through, at a steady level.
      const bool start = wet_ == 0.0f;
      if (down_) {
        SetDownVoices(pitch, start);
      } else if (start) {
        ResetVoices();
        StartVoices();
      }
    }
    // When turning off, the ratio and the share stay while fading out.
    if (down_ && (wet_ > 0.0f || wet_target_ > 0.0f)) {
      UpdateDownVoices(static_cast<int32_t>(block_size));
    }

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
      // its 16-bit line), hence the 2. The cloud's two voices are uncorrelated,
      // so their sum is scaled by 1 / sqrt(2) to keep the level of one. Direct
      // and shifted signals are uncorrelated too, so they are crossfaded at
      // about constant power.
      const float voices = Process(0.5f * (in.l + in.r));
      // Squared, so that the shimmer comes in gradually as TUNE leaves 0:
      // about -15 dB a third of the way through the knob's ramp, -7 dB half
      // way.
      const float wet = wet_ * wet_;
      *direct_gain = 1.0f - wet * wet;
      *shifted = 2.0f * 0.7071f * wet * (2.0f - wet) * voices;
    } else {
      // The shifter works on the tail (scaled by kShimmerTailLevel and
      // soft-limited, so a loud tail cannot clip the line), and the
      // unshifted input stays in, turned down by what the octaves add. The
      // grains and the down voices carry their interval's feedback gain (see
      // StartGrain() and SetDownVoices()).
      const float voices = Process(
          2.0f * stmlib::SoftClip(0.5f * kShimmerTailLevel * tail));
      // The feedback grows as TUNE leaves 0, squared here too: in proportion
      // to the knob, the first octave was within 11 dB of its full level
      // after a fifth of the ramp. Squared it is about 25 dB below there,
      // and 10 dB below half way. Every pass is scaled again, so the nth
      // octave comes in as wet^n, after the ones before it.
      const float wet = wet_ * wet_;
      *direct_gain = 1.0f - (1.0f - tail_direct_) * wet;
      *shifted = feedback_gain_ * (1.0f / kShimmerTailLevel) * wet * voices;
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

  // Two heads that take turns, crossfading.
  struct DownVoice {
    float delay[2];     // as in Grain
    float rate[2];
    int32_t newest;     // the head that is fading in
    int32_t countdown;  // samples until the next splice
    float phase;        // 0 to 1 from one splice to the next
    float ratio;        // taken by the next head
    float gain;
    float gain_target;
    LowPass4 lp;        // against the images (see kShimmerImageLowPass)

    // The search for the next head's start point. Start points are counted
    // in line samples further back than where the head that is playing will
    // be at the splice, which is at |base| in the line.
    bool searching;
    bool refining;
    int32_t base;
    int32_t offset;       // to compare next, counting down
    int32_t last_offset;
    int32_t best_offset;
    float best_match;
  };

  // In the same memory as the cloud's voices.
  struct DownState {
    DownVoice voices[2];
    int32_t low;  // which voice plays the lower of the two steps
    stmlib::Svf low_cut;
  };

  // The cloud's voices take 328 bytes. The size is kept at what it was with
  // the filter that used to follow them, as the length of the line sets the
  // length of the grains at +24.
  enum { kStateSize = 376 };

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

  // The down voices, in the memory of the cloud's (out of the
  // always-allocated RAM, like them).
  inline DownState* down() const {
    return reinterpret_cast<DownState*>(voices_);
  }

  // The allpasses' line, right after the voices.
  inline int16_t* diffuser() const {
    return reinterpret_cast<int16_t*>(
        reinterpret_cast<uint8_t*>(voices_) + kStateSize);
  }

  // The delay line, right after the allpasses' line.
  inline int16_t* line() const {
    return diffuser() + kShimmerDiffuserSize;
  }

  // Silences the allpasses, the delay line and the pre-filter.
  void ClearLines() {
    memset(diffuser(), 0,
           (kShimmerDiffuserSize + size_ + 3) * sizeof(int16_t));
    hp_.Reset();
    lp_.Reset();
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

  // Start points for a head at |ratio|, in line samples behind the newest
  // one: young enough to play for two hops without falling off the line, old
  // enough for SearchStep(). Close to a ratio of 1 the heads hardly fall
  // back, so there they must start further back for what the search compares
  // with to be stored in time.
  static int32_t MinDownDelay(float ratio) {
    const int32_t travel = static_cast<int32_t>(
        (1.0f - ratio) * static_cast<float>(kShimmerDownHop / 2));
    const int32_t min = kShimmerMatchSize + kShimmerDownMargin +
        kShimmerSearchLead;
    const int32_t min_stored = kShimmerMatchSize + kShimmerDownMargin +
        kShimmerSearchTime / 2 - travel;
    return min_stored > min ? min_stored : min;
  }
  int32_t MaxDownDelay(float ratio) const {
    const int32_t travel = static_cast<int32_t>(
        (1.0f - ratio) * static_cast<float>(kShimmerDownHop));
    const int32_t max = static_cast<int32_t>(size_) - kShimmerDownMargin -
        travel;
    const int32_t max_searched = MinDownDelay(ratio) + kShimmerSearchRange;
    return max < max_searched ? max : max_searched;
  }

  static float DownLevel(float ratio) {
    float level = kShimmerDownLevel * 0.5f / ratio;
    CONSTRAIN(level, kShimmerDownLevel, kShimmerDownMaxLevel);
    return level;
  }

  void StartDownVoice(DownVoice* voice, float ratio, int32_t countdown) {
    for (int32_t i = 0; i < 2; ++i) {
      voice->delay[i] = 2.0f * static_cast<float>(MinDownDelay(ratio));
      voice->rate[i] = 1.0f - ratio;
    }
    voice->newest = 0;
    voice->countdown = countdown;
    voice->ratio = ratio;
    voice->gain = 0.0f;
    voice->searching = false;
    voice->best_offset = 0;
    voice->lp.Reset();
    voice->lp.set_f(kShimmerImageLowPass * ratio / kShimmerSampleRate);
  }

  // Sets the ratio and the level of both down voices for TUNE, from
  // |ratio_low_| and |share_|. |start|: from silence.
  void SetDownVoices(float pitch, bool start) {
    DownState* down = this->down();
    if (start) {
      down->low = 0;
      down->low_cut.Reset();
      for (int32_t i = 0; i < 2; ++i) {
        StartDownVoice(&down->voices[i], ratio_low_, kShimmerDownHop);
      }
    } else {
      // At a step the voice that played the upper one now plays the lower
      // one, or the other way round.
      const float change = ratio_low_ / down->voices[down->low].ratio;
      if (change > 1.4142f || change < 0.7071f) {
        down->low ^= 1;
      }
    }

    // The two steps crossfade at constant power. The -12 copy at -24 does
    // not go through silence on the way to or from -12.
    const float feed_gain = feed_ == SHIMMER_FEED_TAIL
        ? kShimmerTailGain[SHIMMER_INTERVAL_DOWN] : 1.0f;
    const float level_low = feed_gain * DownLevel(ratio_low_);
    const float level_high = feed_gain * DownLevel(2.0f * ratio_low_);
    float copy = (kShimmerDownCopyStart - pitch) / kShimmerDownCopyRange;
    CONSTRAIN(copy, 0.0f, 1.0f);
    copy *= kShimmerDownCopy * level_low;
    for (int32_t i = 0; i < 2; ++i) {
      DownVoice* voice = &down->voices[down->low ^ i];
      const DownVoice& other = down->voices[down->low ^ i ^ 1];
      const float ratio = i ? 2.0f * ratio_low_ : ratio_low_;
      const float gain = i
          ? sqrtf(share_ * level_high * level_high +
              (1.0f - share_) * copy * copy)
          : level_low * sqrtf(1.0f - share_);
      if (gain > 0.0f) {
        if (voice->gain == 0.0f) {
          int32_t countdown = other.countdown + kShimmerDownStagger;
          if (countdown > kShimmerDownHop) {
            countdown -= kShimmerDownHop;
          }
          StartDownVoice(voice, ratio, countdown);
          voice->gain = start ? gain : 0.0f;
        }
      }
      if (gain > 0.0f || i == 0) {
        voice->ratio = ratio;
      }
      voice->gain_target = gain;
    }

    float low_cut = kShimmerLowCut * ratio_low_ * (1.0f + share_);
    CONSTRAIN(low_cut, kShimmerLowCutMin, kShimmerLowCutMax);
    down->low_cut.set_f_q<stmlib::FREQUENCY_ACCURATE>(
        low_cut / kShimmerSampleRate, 0.7071f);
  }

  // Once per block: splices and searches.
  void UpdateDownVoices(int32_t block_size) {
    for (int32_t i = 0; i < 2; ++i) {
      DownVoice* voice = &down()->voices[i];
      if (voice->gain == 0.0f && voice->gain_target == 0.0f) {
        continue;
      }
      // A voice that started closer to its first splice than a search takes
      // goes without one, as there would be too much to do in each block: its
      // next head simply carries on from where the first one is.
      const int32_t started = kShimmerSearchTime - voice->countdown;
      if (voice->countdown <= 0) {
        Splice(voice);
      } else if (voice->searching || (started >= 0 && started < block_size)) {
        SearchStep(voice, block_size);
      }
      voice->phase = 1.0f - static_cast<float>(voice->countdown) *
          (1.0f / static_cast<float>(kShimmerDownHop));
      voice->countdown -= block_size;
    }
  }

  void Splice(DownVoice* voice) {
    const int32_t playing = voice->newest;
    const int32_t next = playing ^ 1;
    const float ratio = voice->ratio;
    float delay = voice->delay[playing] +
        2.0f * static_cast<float>(voice->best_offset);
    CONSTRAIN(
        delay,
        2.0f * static_cast<float>(MinDownDelay(ratio)),
        2.0f * static_cast<float>(MaxDownDelay(ratio)));
    if (voice->rate[next] != 1.0f - ratio) {
      voice->lp.set_f(kShimmerImageLowPass * ratio / kShimmerSampleRate);
    }
    voice->delay[next] = delay;
    voice->rate[next] = 1.0f - ratio;
    voice->newest = next;
    voice->countdown = kShimmerDownHop;
    voice->searching = false;
    voice->best_offset = 0;
  }

  // Part of the search for the next head's start point, a similar amount of
  // work in each block: at most 14 comparisons of 96 samples. First every 4th
  // point on every 8th sample, from the oldest to the newest, as the newest
  // ones need samples that are only stored by then; then the 9 points around
  // the best one, on every 2nd sample.
  void SearchStep(DownVoice* voice, int32_t block_size) {
    const int32_t size = static_cast<int32_t>(size_);
    if (!voice->searching) {
      // Where the head that is playing will be at the splice.
      const int32_t playing = voice->newest;
      const int32_t delay = static_cast<int32_t>(
          0.5f * (voice->delay[playing] + voice->rate[playing] *
              static_cast<float>(voice->countdown)));
      voice->base = head_ + voice->countdown / 2 - delay;
      if (voice->base < 0) {
        voice->base += size;
      } else if (voice->base >= size) {
        voice->base -= size;
      }
      voice->offset = MaxDownDelay(voice->ratio) - delay;
      voice->last_offset = MinDownDelay(voice->ratio) - delay;
      voice->best_match = -1e30f;
      voice->searching = true;
      voice->refining = false;
    }

    int32_t step = kShimmerSearchStep;
    int32_t stride = kShimmerCoarseStride;
    int32_t count;
    if (voice->countdown > kShimmerRefineTime) {
      const int32_t blocks = (voice->countdown - kShimmerRefineTime +
          block_size - 1) / block_size;
      count = (voice->offset - voice->last_offset) /
          (kShimmerSearchStep * blocks) + 1;
    } else {
      if (!voice->refining) {
        voice->offset = voice->best_offset + kShimmerSearchStep;
        voice->last_offset = voice->best_offset - kShimmerSearchStep;
        voice->best_match = -1e30f;
        voice->refining = true;
      }
      step = 1;
      stride = kShimmerRefineStride;
      count = kShimmerRefinePerBlock;
    }
    while (count-- && voice->offset >= voice->last_offset) {
      int32_t start = voice->base - voice->offset;
      if (start < 0) {
        start += size;
      } else if (start >= size) {
        start -= size;
      }
      const float match = Match(
          voice->base, start, kShimmerMatchSize / stride, stride);
      // On a tie (silence) the most recent point wins.
      if (match >= voice->best_match) {
        voice->best_match = match;
        voice->best_offset = voice->offset;
      }
      voice->offset -= step;
    }
  }

  // How well |count| samples of the line from |b| on match those from |a|
  // on: their correlation, squared with its sign kept, over the power of
  // those from |b| on.
  float Match(int32_t a, int32_t b, int32_t count, int32_t stride) const {
    const int32_t size = static_cast<int32_t>(size_);
    int64_t correlation = 0;
    int64_t power = 0;
    while (count > 0) {
      // Up to where one of them reaches the end of the line.
      int32_t n = (size - 1 - (a > b ? a : b)) / stride + 1;
      if (n > count) {
        n = count;
      }
      count -= n;
      const int16_t* p = &line()[a];
      const int16_t* q = &line()[b];
      a += n * stride;
      b += n * stride;
      do {
        const int32_t y = *q;
        correlation += static_cast<int64_t>(*p * y);
        power += static_cast<int64_t>(y * y);
        p += stride;
        q += stride;
      } while (--n);
      if (a >= size) {
        a -= size;
      }
      if (b >= size) {
        b -= size;
      }
    }
    const float c = static_cast<float>(correlation);
    return c * fabsf(c) / (static_cast<float>(power) + 1.0f);
  }

  // The down voices' sum, in the same units as the cloud's.
  inline float ProcessDownVoices(float age, int32_t head) {
    DownState* down = this->down();
    float sum = 0.0f;
    for (int32_t i = 0; i < 2; ++i) {
      DownVoice* voice = &down->voices[i];
      if (voice->gain == 0.0f && voice->gain_target == 0.0f) {
        continue;
      }
      const int32_t newest = voice->newest;
      const float x = Read(voice->delay[newest], age, head);
      const float y = Read(voice->delay[newest ^ 1], age, head);
      // Rising half of a Hann window; the other head gets 1 minus it.
      const float w = stmlib::Interpolate(
          lut_window, voice->phase, LUT_WINDOW_SIZE - 1);
      voice->delay[0] += voice->rate[0];
      voice->delay[1] += voice->rate[1];
      voice->phase += 1.0f / static_cast<float>(kShimmerDownHop);
      SLEW(voice->gain, voice->gain_target,
           1.0f / (kShimmerSlewTime * kShimmerSampleRate));
      sum += voice->gain * voice->lp.Process(y + (x - y) * w);
    }
    sum = down->low_cut.Process<stmlib::FILTER_MODE_HIGH_PASS>(sum);
    return sum * (1.0f / kShimmerStoreScale);
  }

  // Stores |x| and returns the two voices' shifted signals, added, at the
  // level of |x|.
  inline float Process(float x) {
    Write(x);
    SLEW(wet_, wet_target_, 1.0f / (kShimmerSlewTime * kShimmerSampleRate));
    // Where the voices read this sample, looked up once (see Read()).
    const float age = stored_now_ ? 0.0f : 1.0f;
    const int32_t head = head_;
    if (down_) {
      return ProcessDownVoices(age, head);
    }
    const bool update_gain =
        (gain_counter_++ & (kShimmerGainUpdatePeriod - 1)) == 0;
    const float voice_1 = ProcessVoice(0, update_gain, age, head);
    return voice_1 + ProcessVoice(1, update_gain, age, head);
  }

  // Stores |x|, filtered and (for the cloud) diffused, every other sample:
  // the line is at half the sample rate (the low-pass keeps the input mostly
  // below its 8 kHz limit).
  inline void Write(float x) {
    x = hp_.Process<stmlib::FILTER_MODE_HIGH_PASS>(x);
    x = lp_.Process(x);
    if (!down_) {
      x = Diffuse(x);
    }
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
  }

  Voice* voices_;  // or the down voices, see down()
  int32_t diffuser_head_;
  size_t size_;
  int32_t head_;
  uint8_t gain_counter_;  // only its lowest bits count
  bool down_;  // the down voices are in use, not the cloud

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
