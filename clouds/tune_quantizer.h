// Monsoon: TUNE knob quantizer.
//
// MIT license, like the rest of the Mutable Instruments code in this
// repository (see http://creativecommons.org/licenses/MIT/).
//
// -----------------------------------------------------------------------------
//
// The knob's travel is split into equal zones, one per step, so the knob only
// gives -24, -12, 0, +12 or +24 semitones (center = 0). To stop pot noise at a
// zone edge from flipping the pitch back and forth by an octave, the current
// step is kept until the knob moves past the edge by a small margin
// (hysteresis).
//
// The Looping delay shimmer reads the knob through Blend() instead: there the
// shimmer moves from one step to the next along ramps as the knob turns, with
// flat stretches at the steps. The ramps from 0 to +-12, where the shimmer
// fades in, are the longest.
//
// No hardware dependencies, so it can be tested on a desktop.

#ifndef CLOUDS_TUNE_QUANTIZER_H_
#define CLOUDS_TUNE_QUANTIZER_H_

#include "stmlib/stmlib.h"

namespace clouds {

// Blend()'s layout, the same on both sides of noon, as distances from noon
// in shares of the knob's whole travel:
// - no shimmer up to kTuneBlendZero (8 % of the travel around noon);
// - a ramp to +-12 at kTuneBlendOctave (18 %);
// - +-12 up to kTuneBlendOctaveEnd (5.5 %);
// - a ramp to +-24 at kTuneBlendTwoOctaves (12.5 %);
// - +-24 from there to the end (10 %: the pot may not quite reach it).
// The 0 and +-12 stretches stay inside Process()'s zones for those steps,
// clear of its hysteresis, so a knob left there gives the same step when
// freezing makes TUNE set the loop's speed instead (through Process()).
const float kTuneBlendZero = 0.04f;
const float kTuneBlendOctave = 0.22f;
const float kTuneBlendOctaveEnd = 0.275f;
const float kTuneBlendTwoOctaves = 0.4f;

class TuneQuantizer {
 public:
  TuneQuantizer() { }
  ~TuneQuantizer() { }

  enum { kNumSteps = 5 };

  void Init() {
    step_ = kNumSteps / 2;  // 0 semitones until the first reading
  }

  // |knob| is the smoothed TUNE pot reading, 0.0 to 1.0. Returns semitones.
  float Process(float knob) {
    // Hysteresis: 2% of the knob's whole travel, expressed in steps.
    const float margin = 0.02f * static_cast<float>(kNumSteps);

    const float x = knob * static_cast<float>(kNumSteps);  // 0 .. kNumSteps
    if (x < static_cast<float>(step_) - margin ||
        x > static_cast<float>(step_ + 1) + margin) {
      int32_t step = static_cast<int32_t>(x);
      CONSTRAIN(step, 0, kNumSteps - 1);
      step_ = step;
    }
    return Semitones(step_);
  }

  // The same knob as a position between two steps: |*low| is the step at or
  // below it (semitones) and |*blend| (0 to 1) how far it is towards the
  // step above (12 semitones higher). Exactly 0 or 1 on the flat stretches,
  // so the steps stay pure. No hysteresis: it follows the knob.
  void Blend(float knob, float* low, float* blend) const {
    const float d = knob - 0.5f;
    const float a = d < 0.0f ? -d : d;
    // Octaves from noon, 0 to 2: exactly 0, 1 or 2 on the flat stretches.
    float octaves;
    if (a <= kTuneBlendZero) {
      octaves = 0.0f;
    } else if (a < kTuneBlendOctave) {
      octaves = (a - kTuneBlendZero) / (kTuneBlendOctave - kTuneBlendZero);
    } else if (a <= kTuneBlendOctaveEnd) {
      octaves = 1.0f;
    } else if (a < kTuneBlendTwoOctaves) {
      octaves = 1.0f + (a - kTuneBlendOctaveEnd) /
          (kTuneBlendTwoOctaves - kTuneBlendOctaveEnd);
    } else {
      octaves = 2.0f;
    }
    // Steps 0 to kNumSteps - 1 (-24 to +24): the one at or below the knob,
    // and how far it is towards the next one.
    const float x = static_cast<float>(kNumSteps / 2) +
        (d < 0.0f ? -octaves : octaves);
    int32_t step = static_cast<int32_t>(x);
    CONSTRAIN(step, 0, kNumSteps - 2);
    *low = Semitones(step);
    *blend = x - static_cast<float>(step);
  }

 private:
  // -24, -12, 0, +12, +24.
  static float Semitones(int32_t step) {
    return 12.0f * static_cast<float>(step - kNumSteps / 2);
  }

  int32_t step_;
};

}  // namespace clouds

#endif  // CLOUDS_TUNE_QUANTIZER_H_
