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
// No hardware dependencies, so it can be tested on a desktop.

#ifndef CLOUDS_TUNE_QUANTIZER_H_
#define CLOUDS_TUNE_QUANTIZER_H_

#include <stdint.h>

namespace clouds {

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
    static const float kSemitones[kNumSteps] = {
      -24.0f, -12.0f, 0.0f, 12.0f, 24.0f
    };
    // Hysteresis: 2% of the knob's whole travel, expressed in steps.
    const float margin = 0.02f * static_cast<float>(kNumSteps);

    const float x = knob * static_cast<float>(kNumSteps);  // 0 .. kNumSteps
    if (x < static_cast<float>(step_) - margin ||
        x > static_cast<float>(step_ + 1) + margin) {
      int32_t step = static_cast<int32_t>(x);
      if (step < 0) step = 0;
      if (step > kNumSteps - 1) step = kNumSteps - 1;
      step_ = step;
    }
    return kSemitones[step_];
  }

  int32_t step() const { return step_; }

 private:
  int32_t step_;
};

}  // namespace clouds

#endif  // CLOUDS_TUNE_QUANTIZER_H_
