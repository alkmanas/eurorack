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
// Main processing class.

#ifndef CLOUDS_DSP_GRANULAR_PROCESSOR_H_
#define CLOUDS_DSP_GRANULAR_PROCESSOR_H_

#include "stmlib/stmlib.h"
#include "stmlib/dsp/filter.h"

#include "clouds/dsp/correlator.h"
#include "clouds/dsp/frame.h"
#include "clouds/dsp/fx/diffuser.h"
#include "clouds/dsp/fx/shimmer_shifter.h"
#include "clouds/dsp/fx/reverb.h"
#include "clouds/dsp/resonestor.h"
#include "clouds/dsp/fx/oliverb.h"
#include "clouds/dsp/granular_processor.h"
#include "clouds/dsp/granular_sample_player.h"
#include "clouds/dsp/looping_sample_player.h"
#include "clouds/dsp/pvoc/phase_vocoder.h"
#include "clouds/dsp/sample_rate_converter.h"
#include "clouds/dsp/wsola_sample_player.h"

namespace clouds {

const int32_t kDownsamplingFactor = 2;

// Monsoon: switching the Looping delay ping-pong on or off fades it in or
// out over this many blocks (1 ms each).
const uint8_t kPingPongFadeBlocks = 32;

// Monsoon: in mono Looping delay, how far apart (in seconds) the two delay
// times must be for both to be fully fed back (see Process()).
const float kMonoTapsApart = 0.05f;

enum PlaybackMode {
  PLAYBACK_MODE_GRANULAR,
  PLAYBACK_MODE_STRETCH,
  PLAYBACK_MODE_LOOPING_DELAY,
  PLAYBACK_MODE_SPECTRAL,
  PLAYBACK_MODE_OLIVERB,
  PLAYBACK_MODE_RESONESTOR,
  PLAYBACK_MODE_LAST
};

// State of the recording buffer as saved in one of the 4 sample memories.
struct PersistentState {
  int32_t write_head[2];
  uint8_t quality;
  uint8_t spectral;
  uint8_t block_float;  // Monsoon: was padding, so older saves give 0
};

// Data block as saved in one of the 4 sample memories.
struct PersistentBlock {
  uint32_t tag;
  uint32_t size;
  void* data;
};

class GranularProcessor {
 public:
  GranularProcessor() { }
  ~GranularProcessor() { }
  
  void Init(
      void* large_buffer,
      size_t large_buffer_size,
      void* small_buffer,
      size_t small_buffer_size);

  void Process(ShortFrame* input, ShortFrame* output, size_t size);
  void Prepare();
  
  inline Parameters* mutable_parameters() {
    return &parameters_;
  }

  inline const Parameters& parameters() const {
    return parameters_;
  }
  
  inline void ToggleFreeze() {
    parameters_.freeze = !parameters_.freeze;
  }
  inline void ToggleReverse() {
    parameters_.granular.reverse = !parameters_.granular.reverse;
  }

  inline bool frozen() const {
    return parameters_.freeze;
  }

  inline bool reversed() const {
    return parameters_.granular.reverse;
  }

  inline void set_silence(bool silence) {
    silence_ = silence;
  }
  
  inline void set_bypass(bool bypass) {
    bypass_ = bypass;
  }
  
  inline bool bypass() const {
    return bypass_;
  }
  
  // Monsoon: where the Looping delay shimmer takes its signal from.
  inline void set_shimmer_feed(ShimmerFeed feed) {
    shimmer_shifter_.set_feed(feed);
  }
  inline ShimmerFeed shimmer_feed() const {
    return shimmer_shifter_.feed();
  }

  // Monsoon: Looping delay ping-pong, switched by the Write button.
  inline void set_ping_pong(bool ping_pong) {
    ping_pong_ = ping_pong;
  }
  inline bool ping_pong() const {
    return ping_pong_;
  }

  // Monsoon: how the Looping delay goes to a new delay time.
  inline void set_delay_move(DelayMove delay_move) {
    parameters_.delay_move = delay_move;
  }

  inline void set_playback_mode(PlaybackMode playback_mode) {
    playback_mode_ = playback_mode;
    if (block_float_) {
      set_quality(1);  // Monsoon: its number of channels depends on the mode
    }
  }
  
  inline PlaybackMode playback_mode() const { return playback_mode_; }

  // Increments once per delay time in Looping delay mode (once per loop when
  // frozen). Written by the audio interrupt, read by the UI to flash LED 1.
  inline uint16_t delay_clock_ticks() const { return delay_clock_ticks_; }

  // Monsoon: quality 1 (the second LED) is 16-bit mono, except in Looping
  // delay, where it is stereo with the recording stored as 10-bit block
  // floating point: 1.6 s of delay instead of 1.0 s.
  inline void set_quality(int32_t quality) {
    reset_buffers_ = reset_buffers_ || block_float_ != (quality == 1);
    block_float_ = quality == 1;
    set_num_channels(quality == 3 || (quality == 1 &&
        playback_mode_ != PLAYBACK_MODE_LOOPING_DELAY) ? 1 : 2);
    set_low_fidelity(quality >> 1 ? true : false);
  }
  
  inline void set_num_channels(int32_t num_channels) {
    reset_buffers_ = reset_buffers_ || num_channels_ != num_channels;
    num_channels_ = num_channels;
  }
  
  inline void set_low_fidelity(bool low_fidelity) {
    reset_buffers_ = reset_buffers_ || low_fidelity != low_fidelity_;
    low_fidelity_ = low_fidelity;
  }
  
  inline int32_t quality() const {
    if (block_float_) {
      return 1;
    }
    int32_t quality = 0;
    if (num_channels_ == 1) quality |= 1;
    if (low_fidelity_) quality |= 2;
    return quality;
  }
  
  void GetPersistentData(PersistentBlock* block, size_t *num_blocks);
  bool LoadPersistentData(const uint32_t* data);
  void PreparePersistentData();

 private:
  inline int32_t resolution() const {
    return low_fidelity_ ? 8 : 16;
  }

  inline float sample_rate() const {
    return 32000.0f / \
        (low_fidelity_ ? kDownsamplingFactor : 1);
  }
     
  void ResetFilters();
  void ProcessGranular(
      FloatFrame* input,
      FloatFrame* output,
      size_t size,
      float ping_pong_from,
      float ping_pong_to);
  void UpdateDelayClock(size_t size);

  PlaybackMode playback_mode_;
  PlaybackMode previous_playback_mode_;
  // Monsoon: ping-pong on (see set_ping_pong()), and how far it has faded
  // in, from 0 to kPingPongFadeBlocks.
  bool ping_pong_;
  uint8_t ping_pong_fade_;
  int32_t num_channels_;
  bool low_fidelity_;
  // Monsoon: quality 1 is selected, and the buffers hold block floating
  // point (quality 1 in Looping delay; set by Prepare() with the buffers).
  bool block_float_;
  bool block_float_active_;
  
  bool silence_;
  bool bypass_;
  bool reset_buffers_;
  // Delay clock for the LED (see delay_clock_ticks()). 16 bits are enough to
  // see that it moved, and they fit in the padding here.
  volatile uint16_t delay_clock_ticks_;
  float freeze_lp_;
  float dry_wet_;
  // Monsoon: reverb decay set by SIZE in Looping delay (see Process()).
  float reverb_decay_;

  float delay_clock_phase_;

  void* buffer_[2];
  size_t buffer_size_[2];
  
  Correlator correlator_;
  
  GranularSamplePlayer player_;
  WSOLASamplePlayer ws_player_;
  LoopingSamplePlayer looper_;
  PhaseVocoder phase_vocoder_;
  
  Diffuser diffuser_;
  Reverb reverb_;
  Oliverb oliverb_;
  Resonestor resonestor_;
  ShimmerShifter shimmer_shifter_;  // Monsoon: was PitchShifter
  stmlib::Svf fb_filter_[2];
  stmlib::Svf hp_filter_[2];
  stmlib::Svf lp_filter_[2];
  
  AudioBuffer<RESOLUTION_8_BIT_MU_LAW> buffer_8_[2];
  AudioBuffer<RESOLUTION_16_BIT> buffer_16_[2];
  AudioBuffer<RESOLUTION_10_BIT_BLOCK_FLOAT> buffer_bf_[2];
  
  FloatFrame in_[kMaxBlockSize];
  FloatFrame in_downsampled_[kMaxBlockSize / kDownsamplingFactor];
  FloatFrame out_downsampled_[kMaxBlockSize / kDownsamplingFactor];
  FloatFrame out_[kMaxBlockSize];
  FloatFrame fb_[kMaxBlockSize];
  
  int16_t tail_buffer_[2][256];
  
  Parameters parameters_;
  
  SampleRateConverter<-kDownsamplingFactor, 45, src_filter_1x_2_45> src_down_;
  SampleRateConverter<+kDownsamplingFactor, 45, src_filter_1x_2_45> src_up_;
  
  PersistentState persistent_state_;
  
  DISALLOW_COPY_AND_ASSIGN(GranularProcessor);
};

}  // namespace clouds

#endif  // CLOUDS_DSP_GRANULAR_PROCESSOR_H_
