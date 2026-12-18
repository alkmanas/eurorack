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
// The Looping delay shimmer reads the knob through Blend() instead: there each
// zone edge is the middle of a ramp along which the shimmer moves from one
// step to the next as the knob turns, with flat stretches between the ramps.
//
// No hardware dependencies, so it can be tested on a desktop.

#ifndef CLOUDS_TUNE_QUANTIZER_H_
#define CLOUDS_TUNE_QUANTIZER_H_

#include "stmlib/stmlib.h"

namespace clouds {

// Width of each Blend() ramp, as a share of a zone (0.6 = 12 % of the knob's
// travel). The flat stretches left at each step are 0.4 of a zone (8 % of the
// travel), and 0.7 of a zone at both ends.
const float kTuneBlendWidth = 0.6f;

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
    // Step centres at 0 to kNumSteps - 1, zone edges halfway between.
    const float x = knob * static_cast<float>(kNumSteps) - 0.5f;
    int32_t step = static_cast<int32_t>(x);
    CONSTRAIN(step, 0, kNumSteps - 2);
    float b = (x - static_cast<float>(step) - 0.5f) / kTuneBlendWidth + 0.5f;
    CONSTRAIN(b, 0.0f, 1.0f);
    *low = Semitones(step);
    *blend = b;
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
