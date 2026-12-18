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

#include "clouds/dsp/granular_processor.h"

#include <cstring>

#include "clouds/drivers/debug_pin.h"

#include "stmlib/dsp/parameter_interpolator.h"
#include "stmlib/utils/buffer_allocator.h"

#include "clouds/resources.h"

namespace clouds {

using namespace std;
using namespace stmlib;

void GranularProcessor::Init(
    void* large_buffer, size_t large_buffer_size,
    void* small_buffer, size_t small_buffer_size) {
  buffer_[0] = large_buffer;
  buffer_[1] = small_buffer;
  buffer_size_[0] = large_buffer_size;
  buffer_size_[1] = small_buffer_size;
  
  num_channels_ = 2;
  low_fidelity_ = false;
  block_float_ = false;
  block_float_active_ = false;
  bypass_ = false;
  
  src_down_.Init();
  src_up_.Init();
  
  ResetFilters();
  
  previous_playback_mode_ = PLAYBACK_MODE_LAST;
  reset_buffers_ = true;
  dry_wet_ = 0.0f;
  reverb_decay_ = 0.5f;
  shimmer_shifter_.set_feed(SHIMMER_FEED_INPUT);

  delay_clock_phase_ = 0.0f;
  delay_clock_ticks_ = 0;
  ping_pong_ = false;
  ping_pong_fade_ = 0;
}

// Below this period (in seconds) the delay clock stops ticking: faster
// flashing could not be told apart from a steady light.
const float kDelayClockMinPeriod = 0.06f;

// Fastest change of the Looping delay reverb decay: full range in 0.5 s.
const float kReverbDecaySlew = 2.0f / 32000.0f;

// Called once per block in Looping delay mode, after the looper has run.
// Only feeds the LED: it does not touch the audio.
void GranularProcessor::UpdateDelayClock(size_t size) {
  // |size| and the looper's times are both at the processing sample rate,
  // which is halved in the low-fidelity (8-bit) qualities.
  const float min_period = kDelayClockMinPeriod * sample_rate();
  delay_clock_phase_ += static_cast<float>(size);

  if (parameters_.freeze) {
    // Frozen: tick on every loop restart, unless the loop is too short.
    if (looper_.loop_restarted()) {
      if (delay_clock_phase_ >= min_period) {
        ++delay_clock_ticks_;
      }
      delay_clock_phase_ = 0.0f;
    }
  } else {
    // Running: tick once per delay time actually heard.
    const float period = looper_.current_delay();
    if (period < min_period) {
      delay_clock_phase_ = 0.0f;
    } else if (delay_clock_phase_ >= period) {
      delay_clock_phase_ -= period;
      if (delay_clock_phase_ >= period) {
        delay_clock_phase_ = 0.0f;
      }
      ++delay_clock_ticks_;
    }
  }
}

void GranularProcessor::ResetFilters() {
  for (int32_t i = 0; i < 2; ++i) {
    fb_filter_[i].Init();
    lp_filter_[i].Init();
    hp_filter_[i].Init();
  }
}

void GranularProcessor::ProcessGranular(
    FloatFrame* input,
    FloatFrame* output,
    size_t size,
    float ping_pong_from,
    float ping_pong_to) {
  // At the exception of the spectral mode, all modes require the incoming
  // audio signal to be written to the recording buffer.
  if (playback_mode_ != PLAYBACK_MODE_SPECTRAL &&
      playback_mode_ != PLAYBACK_MODE_RESONESTOR) {
    const float* input_samples = &input[0].l;
    const bool play = !parameters_.freeze ||
      playback_mode_ == PLAYBACK_MODE_OLIVERB;
    for (int32_t i = 0; i < num_channels_; ++i) {
      if (block_float_active_) {
        buffer_bf_[i].WriteFade(&input_samples[i], size, 2, play);
      } else if (resolution() == 8) {
        buffer_8_[i].WriteFade(&input_samples[i], size, 2, play);
      } else {
        buffer_16_[i].WriteFade(&input_samples[i], size, 2, play);
      }
    }
  }
  
  switch (playback_mode_) {
    case PLAYBACK_MODE_GRANULAR:
      // In Granular mode, DENSITY is a meta parameter.
      parameters_.granular.use_deterministic_seed = parameters_.density < 0.5f;
      if (parameters_.density >= 0.53f) {
        parameters_.granular.overlap = (parameters_.density - 0.53f) * 2.12f;
      } else if (parameters_.density <= 0.47f) {
        parameters_.granular.overlap = (0.47f - parameters_.density) * 2.12f;
      } else {
        parameters_.granular.overlap = 0.0f;
      }

#ifdef CLOUDS_QUANTIZE_SEMITONES
      // Quantize pitch to closest semitone
      if (parameters_.pitch < 0.5f) parameters_.pitch -= 0.5f;
      parameters_.pitch = static_cast<int>(parameters_.pitch + 0.5f);
#endif

      // And TEXTURE too.
      parameters_.granular.window_shape = parameters_.texture < 0.75f
          ? parameters_.texture * 1.333f : 1.0f;
  
      if (resolution() == 8) {
        player_.Play(buffer_8_, parameters_, &output[0].l, size);
      } else {
        player_.Play(buffer_16_, parameters_, &output[0].l, size);
      }
      break;

    case PLAYBACK_MODE_STRETCH:
      if (resolution() == 8) {
        ws_player_.Play(buffer_8_, parameters_, &output[0].l, size);
      } else {
        ws_player_.Play(buffer_16_, parameters_, &output[0].l, size);
      }
      break;

    case PLAYBACK_MODE_LOOPING_DELAY:
      if (block_float_active_) {
        looper_.Play(buffer_bf_, parameters_, ping_pong_from, ping_pong_to,
                     &output[0].l, size);
      } else if (resolution() == 8) {
        looper_.Play(buffer_8_, parameters_, ping_pong_from, ping_pong_to,
                     &output[0].l, size);
      } else {
        looper_.Play(buffer_16_, parameters_, ping_pong_from, ping_pong_to,
                     &output[0].l, size);
      }
      UpdateDelayClock(size);
      break;

    case PLAYBACK_MODE_SPECTRAL:
      {
        parameters_.spectral.quantization = parameters_.texture;
        parameters_.spectral.refresh_rate = 0.01f + 0.99f * parameters_.density;
        float warp = parameters_.size - 0.5f;
        parameters_.spectral.warp = 4.0f * warp * warp * warp + 0.5f;
        
        float randomization = parameters_.density - 0.5f;
        randomization *= randomization * 4.2f;
        randomization -= 0.05f;
        CONSTRAIN(randomization, 0.0f, 1.0f);
        parameters_.spectral.phase_randomization = randomization;
        phase_vocoder_.Process(parameters_, input, output, size);
        
        if (num_channels_ == 1) {
          for (size_t i = 0; i < size; ++i) {
            output[i].r = output[i].l;
          }
        }
      }
      break;

    case PLAYBACK_MODE_OLIVERB:
      {

        // Pre-delay, controlled by position or tap tempo sync
        Parameters p = {
          ws_player_.synchronized() ?
          parameters_.position :
          parameters_.position * 0.25f, // position;
          0.1f, // size;
          0.0f, // pitch;
          0.0f, // density;
          0.5f, // texture;
          1.0f, // dry_wet;
          0.0f, // stereo_spread;
          0.0f, // feedback;
          0.0f, // reverb;
          0.0f, // freeze;
          parameters_.trigger, // trigger;
          0.0f // gate;
        };

        if (resolution() == 8) {
          ws_player_.Play(buffer_8_, p, &output[0].l, size);
        } else {
          ws_player_.Play(buffer_16_, p, &output[0].l, size);
        }

        // Settings of the reverb
        oliverb_.set_diffusion(0.3f + 0.5f * parameters_.stereo_spread);
        oliverb_.set_size(0.05f + 0.94f * parameters_.size);
        oliverb_.set_mod_rate(parameters_.feedback);
        oliverb_.set_mod_amount(parameters_.reverb * 300.0f);
        oliverb_.set_ratio(SemitonesToRatio(parameters_.pitch));

        float x = parameters_.pitch;
        const float limit = 0.7f;
        const float slew = 0.4f;

        float wet =
          x < -limit ? 1.0f :
          x < -limit + slew ? 1.0f - (x + limit) / slew:
          x < limit - slew ? 0.0f :
          x < limit ? 1.0f + (x - limit) / slew:
          1.0f;
        oliverb_.set_pitch_shift_amount(wet);

        if (parameters_.freeze) {
          oliverb_.set_input_gain(0.0f);
          oliverb_.set_decay(1.0f);
          oliverb_.set_lp(1.0f);
          oliverb_.set_hp(0.0f);
        } else {
          oliverb_.set_decay(parameters_.density * 1.3f
                           + 0.15f * abs(parameters_.pitch) / 24.0f);
          oliverb_.set_input_gain(0.5f);
          float lp = parameters_.texture < 0.5f ?
            parameters_.texture * 2.0f : 1.0f;
          float hp = parameters_.texture > 0.5f ?
            (parameters_.texture - 0.5f) * 2.0f : 0.0f;
          oliverb_.set_lp(0.03f + 0.9f * lp);
          oliverb_.set_hp(0.01f + 0.2f * hp); // the small offset
                                                  // gets rid of
                                                  // feedback of large
                                                  // DC offset.
        }
        oliverb_.Process(output, size);
      }
      break;

  case PLAYBACK_MODE_RESONESTOR:
    {
      copy(&input[0], &input[size], &output[0]);

      resonestor_.set_pitch(parameters_.pitch);
      resonestor_.set_chord(parameters_.size);
      resonestor_.set_trigger(parameters_.trigger);
      resonestor_.set_burst_damp(parameters_.position);
      resonestor_.set_burst_comb((1.0f - parameters_.position));
      resonestor_.set_burst_duration((1.0f - parameters_.position));
      resonestor_.set_spread_amount(parameters_.reverb);
      resonestor_.set_stereo(parameters_.stereo_spread < 0.5f ? 0.0f :
        (parameters_.stereo_spread - 0.5f) * 2.0f);
      resonestor_.set_separation(parameters_.stereo_spread > 0.5f ? 0.0f :
                                (0.5f - parameters_.stereo_spread) * 2.0f);
      resonestor_.set_freeze(parameters_.freeze);
      resonestor_.set_harmonicity(1.0f - (parameters_.feedback * 0.5f));
      resonestor_.set_distortion(parameters_.dry_wet);

      float t = parameters_.texture;
      if (t < 0.5f) {
        resonestor_.set_narrow(0.001f);
        float l = 1.0f - (0.5f - t) / 0.5f;
        l = l * (1.0f - 0.08f) + 0.08f;
        resonestor_.set_damp(l * l);
      } else {
        resonestor_.set_damp(1.0f);
        float n = (t - 0.5f) / 0.5f * 1.35f;
        n *= n * n * n;
        resonestor_.set_narrow(0.001f + n * n * 0.6f);
      }

      float d = (parameters_.density - 0.05f) / 0.9f;
      if (d < 0.0f) d = 0.0f;
      d *= d * d;
      d *= d * d;
      d *= d * d;
      resonestor_.set_feedback(d * 20.0f);

      resonestor_.Process(output, size);
    }
    break;

    default:
      break;
  }
}

void GranularProcessor::Process(
    ShortFrame* input,
    ShortFrame* output,
    size_t size) {
  // TIC
  if (bypass_) {
    copy(&input[0], &input[size], &output[0]);
    return;
  }
  
  if (silence_ || reset_buffers_ ||
      previous_playback_mode_ != playback_mode_) {
    short* output_samples = &output[0].l;
    fill(&output_samples[0], &output_samples[size << 1], 0);
    return;
  }
  
  // Convert input buffers to float, and mixdown for mono processing.
  for (size_t i = 0; i < size; ++i) {
    in_[i].l = static_cast<float>(input[i].l) / 32768.0f;
    in_[i].r = static_cast<float>(input[i].r) / 32768.0f;
  }

  // Monsoon: how much of the Looping delay ping-pong is on, at the start and
  // the end of this block: it fades in and out over kPingPongFadeBlocks.
  const bool looping_delay = playback_mode_ == PLAYBACK_MODE_LOOPING_DELAY;
  const float ping_pong_from =
      static_cast<float>(ping_pong_fade_) / kPingPongFadeBlocks;
  if (looping_delay) {
    if (ping_pong_ && ping_pong_fade_ < kPingPongFadeBlocks) {
      ++ping_pong_fade_;
    } else if (!ping_pong_ && ping_pong_fade_ > 0) {
      --ping_pong_fade_;
    }
  }
  const float ping_pong_to =
      static_cast<float>(ping_pong_fade_) / kPingPongFadeBlocks;
  const bool ping_pong = looping_delay &&
      (ping_pong_from > 0.0f || ping_pong_to > 0.0f);
  const float ping_pong_increment =
      (ping_pong_to - ping_pong_from) / static_cast<float>(size);

  if (num_channels_ == 1) {
    // In mono Stretch, stereo spread controls input crossfade. Monsoon: in
    // Looping delay STER sets the smear (see below): the inputs are mixed.
    const float xfade = playback_mode_ == PLAYBACK_MODE_STRETCH
        ? parameters_.stereo_spread
        : 0.5f;
    for (size_t i = 0; i < size; ++i) {
      in_[i].l = in_[i].l * (1.0f - xfade) + in_[i].r * xfade;
      in_[i].r = in_[i].l;
    }
  } else if (ping_pong) {
    // Monsoon: stereo ping-pong (see LoopingSamplePlayer::Play()). The
    // feedback is crossed below, and the new input is mixed to mono and sent
    // into the right channel only, so that a sound in the middle (such as
    // the left input alone, copied to the right one when nothing is plugged
    // into it) changes sides too. The dry signal is left as it is.
    float amount = ping_pong_from;
    for (size_t i = 0; i < size; ++i) {
      amount += ping_pong_increment;
      const float mono = 0.5f * (in_[i].l + in_[i].r);
      in_[i].r += amount * (mono - in_[i].r);
      in_[i].l -= amount * in_[i].l;
    }
  }
  
  // Apply feedback, with high-pass filtering to prevent build-ups at very
  // low frequencies (causing large DC swings).
  float feedback = parameters_.feedback;

  if (playback_mode_ != PLAYBACK_MODE_OLIVERB &&
      playback_mode_ != PLAYBACK_MODE_RESONESTOR) {
    ONE_POLE(freeze_lp_, parameters_.freeze ? 1.0f : 0.0f, 0.0005f)
    float cutoff = (20.0f + 100.0f * feedback * feedback) / sample_rate();
    fb_filter_[0].set_f_q<FREQUENCY_FAST>(cutoff, 0.75f);
    fb_filter_[1].set(fb_filter_[0]);
    fb_filter_[0].Process<FILTER_MODE_HIGH_PASS>(&fb_[0].l, &fb_[0].l, size, 2);
    fb_filter_[1].Process<FILTER_MODE_HIGH_PASS>(&fb_[0].r, &fb_[0].r, size, 2);
    if (looping_delay && num_channels_ == 1) {
      // Monsoon: mono Looping delay records the left channel only, and its
      // two outputs play that recording at two times. Both are fed back, at
      // half level each: every repeat comes back at both times, so with two
      // different times the repeats grow into a denser pattern. Two close
      // times would only comb-filter each other, more on every repeat (and
      // the smear differs between the channels), so the right output's
      // share fades out as the times come closer than kMonoTapsApart: with
      // the same time on both sides this is the mono delay of Clouds.
      // Ping-pong feeds back only the left output (see
      // LoopingSamplePlayer::Play()).
      float apart = fabsf(looper_.current_delay() - looper_.current_delay_r())
          / (kMonoTapsApart * sample_rate());
      if (apart > 1.0f) {
        apart = 1.0f;
      }
      if (apart > 0.0f && (ping_pong_from < 1.0f || ping_pong_to < 1.0f)) {
        float amount = ping_pong_from;
        for (size_t i = 0; i < size; ++i) {
          amount += ping_pong_increment;
          fb_[i].l += 0.5f * apart * (1.0f - amount) * (fb_[i].r - fb_[i].l);
        }
      }
    } else if (ping_pong && ping_pong_from == 1.0f && ping_pong_to == 1.0f) {
      // Monsoon: stereo ping-pong, the feedback crossed: what was heard on
      // the left is recorded on the right, and the other way round.
      for (size_t i = 0; i < size; ++i) {
        const float l = fb_[i].l;
        fb_[i].l = fb_[i].r;
        fb_[i].r = l;
      }
    } else if (ping_pong) {
      float amount = ping_pong_from;
      for (size_t i = 0; i < size; ++i) {
        amount += ping_pong_increment;
        const float l = fb_[i].l;
        fb_[i].l += amount * (fb_[i].r - l);
        fb_[i].r += amount * (l - fb_[i].r);
      }
    }
    float fb_gain = feedback * (2.0f - feedback) * (1.0f - freeze_lp_);
    for (size_t i = 0; i < size; ++i) {
      in_[i].l += fb_gain * (
                             SoftLimit(fb_gain * 1.4f * fb_[i].l + in_[i].l) - in_[i].l);
      in_[i].r += fb_gain * (
                             SoftLimit(fb_gain * 1.4f * fb_[i].r + in_[i].r) - in_[i].r);
    }
  }
  
  if (low_fidelity_) {
    size_t downsampled_size = size / kDownsamplingFactor;
    src_down_.Process(in_, in_downsampled_,size);
    ProcessGranular(in_downsampled_, out_downsampled_, downsampled_size,
                    ping_pong_from, ping_pong_to);
    src_up_.Process(out_downsampled_, out_, downsampled_size);
  } else {
    ProcessGranular(in_, out_, size, ping_pong_from, ping_pong_to);
  }
  
  // Diffusion and pitch-shifting post-processings.
  if (playback_mode_ != PLAYBACK_MODE_SPECTRAL &&
      playback_mode_ != PLAYBACK_MODE_OLIVERB &&
      playback_mode_ != PLAYBACK_MODE_RESONESTOR) {
    float texture = parameters_.texture;
    // Monsoon: in Looping delay DENSITY is the right channel's delay time,
    // and STER sets the smear.
    float diffusion = playback_mode_ == PLAYBACK_MODE_GRANULAR 
        ? texture > 0.75f ? (texture - 0.75f) * 4.0f : 0.0f
        : looping_delay ? parameters_.stereo_spread : parameters_.density;
    diffuser_.set_amount(diffusion);
    diffuser_.Process(out_, size);
  }

  // Apply filters.
  if (playback_mode_ == PLAYBACK_MODE_LOOPING_DELAY ||
      playback_mode_ == PLAYBACK_MODE_STRETCH) {
    float cutoff = parameters_.texture;
    float lp_cutoff = 0.5f * SemitonesToRatio(
        (cutoff < 0.5f ? cutoff - 0.5f : 0.0f) * 216.0f);
    float hp_cutoff = 0.25f * SemitonesToRatio(
        (cutoff < 0.5f ? -0.5f : cutoff - 1.0f) * 216.0f);
    CONSTRAIN(lp_cutoff, 0.0f, 0.499f);
    CONSTRAIN(hp_cutoff, 0.0f, 0.499f);

    lp_filter_[0].set_f_q<FREQUENCY_FAST>(lp_cutoff, 0.9f);
    lp_filter_[0].Process<FILTER_MODE_LOW_PASS>(
        &out_[0].l, &out_[0].l, size, 2);

    lp_filter_[1].set(lp_filter_[0]);
    lp_filter_[1].Process<FILTER_MODE_LOW_PASS>(
        &out_[0].r, &out_[0].r, size, 2);

    hp_filter_[0].set_f_q<FREQUENCY_FAST>(hp_cutoff, 0.9f);
    hp_filter_[0].Process<FILTER_MODE_HIGH_PASS>(
        &out_[0].l, &out_[0].l, size, 2);

    hp_filter_[1].set(hp_filter_[0]);
    hp_filter_[1].Process<FILTER_MODE_HIGH_PASS>(
        &out_[0].r, &out_[0].r, size, 2);
  }
  
  // This is what is fed back. Reverb is not fed back.
  copy(&out_[0], &out_[size], &fb_[0]);

  const float post_gain = 1.2f;

  if (playback_mode_ != PLAYBACK_MODE_RESONESTOR) {
    ParameterInterpolator dry_wet_mod(&dry_wet_, parameters_.dry_wet, size);
    for (size_t i = 0; i < size; ++i) {
      float dry_wet = dry_wet_mod.Next();
      float fade_in = Interpolate(lut_xfade_in, dry_wet, 16.0f);
      float fade_out = Interpolate(lut_xfade_out, dry_wet, 16.0f);
      float l = static_cast<float>(input[i].l) / 32768.0f;
      float r = static_cast<float>(input[i].r) / 32768.0f;
      out_[i].l = l * fade_out + out_[i].l * post_gain * fade_in;
      out_[i].r = r * fade_out + out_[i].r * post_gain * fade_in;
    }
  }

  // Apply the simple post-processing reverb.
  if (playback_mode_ != PLAYBACK_MODE_OLIVERB &&
      playback_mode_ != PLAYBACK_MODE_RESONESTOR) {
    float reverb_amount = parameters_.reverb;

    // Monsoon: in Looping delay SIZE sets the reverb decay (it had nothing
    // else to do while the delay runs) and RVB only the amount. While frozen
    // SIZE sets the loop length, so the decay holds. In the other modes the
    // decay follows RVB as in Clouds. Slew-limited so that unfreezing with
    // SIZE moved doesn't step the tank's feedback gain.
    float decay = reverb_amount;
    if (looping_delay) {
      if (!parameters_.freeze) {
        SLEW(reverb_decay_, parameters_.size,
             kReverbDecaySlew * static_cast<float>(size));
      }
      decay = reverb_decay_;
    }

    reverb_.set_amount(reverb_amount * 0.54f);
    reverb_.set_diffusion(0.7f);
    const float reverb_time = 0.35f + 0.63f * decay;
    reverb_.set_time(reverb_time);
    reverb_.set_input_gain(0.2f);
    reverb_.set_lp(0.6f + 0.37f * feedback);

    if (looping_delay) {
      // Monsoon: in Looping delay the pitch shifter no longer shifts the
      // echoes (which climbed on every repeat): it is a shimmer in the
      // reverb, fed by the reverb's input or by its tail (see
      // shimmer_shifter.h), so the echoes and the feedback stay at their
      // pitch. Between two TUNE steps it crossfades them as the knob turns
      // (shimmer_pitch, shimmer_blend). While frozen and not synced TUNE
      // changes the loop's playback speed instead, so the shimmer fades out.
      const bool tune_sets_loop_speed =
          parameters_.freeze && !looper_.synchronized();
      if (tune_sets_loop_speed) {
        shimmer_shifter_.SetPitch(0.0f, 0.0f, size);
      } else {
        shimmer_shifter_.SetPitch(
            parameters_.shimmer_pitch, parameters_.shimmer_blend, size);
      }
      shimmer_shifter_.set_reverb_time(reverb_time);
      reverb_.Process(out_, &shimmer_shifter_, size);
    } else {
      reverb_.Process(out_, size);
    }
  }

  for (size_t i = 0; i < size; ++i) {
    output[i].l = SoftConvert(out_[i].l);
    output[i].r = SoftConvert(out_[i].r);
  }

  // TOC
}

void GranularProcessor::PreparePersistentData() {
  for (int32_t i = 0; i < 2; ++i) {
    persistent_state_.write_head[i] = block_float_active_
        ? buffer_bf_[i].head()
        : low_fidelity_ ? buffer_8_[i].head() : buffer_16_[i].head();
  }
  persistent_state_.quality = quality();
  persistent_state_.spectral = playback_mode() == PLAYBACK_MODE_SPECTRAL;
  persistent_state_.block_float = block_float_active_;
}

void GranularProcessor::GetPersistentData(
      PersistentBlock* block, size_t *num_blocks) {
  PersistentBlock* first_block = block;
  
  block->tag = FourCC<'s', 't', 'a', 't'>::value;
  block->data = &persistent_state_;
  block->size = sizeof(PersistentState);
  ++block;

  // Create save block holding the audio buffers.
  for (int32_t i = 0; i < num_channels_; ++i) {
    block->tag = FourCC<'b', 'u', 'f', 'f'>::value;
    block->data = buffer_[i];
    block->size = buffer_size_[num_channels_ - 1];
    ++block;
  }
  *num_blocks = block - first_block;
}

bool GranularProcessor::LoadPersistentData(const uint32_t* data) {
  // Force a silent output while the swapping of buffers takes place.
  silence_ = true;
  
  PersistentBlock block[4];
  size_t num_blocks;
  GetPersistentData(block, &num_blocks);
  
  for (size_t i = 0; i < num_blocks; ++i) {
    // Check that the format is correct.
    if (block[i].tag != data[0] || block[i].size != data[1]) {
      silence_ = false;
      return false;
    }
    
    // All good. Load the data. 2 words have already been used for the block tag
    // and the block size.
    data += 2;
    memcpy(block[i].data, data, block[i].size);
    data += block[i].size / sizeof(uint32_t);
    
    if (i == 0) {
      // We now know from which mode the data was saved.
      bool currently_spectral = playback_mode_ == PLAYBACK_MODE_SPECTRAL;
      bool requires_spectral = persistent_state_.spectral;
      if (currently_spectral ^ requires_spectral) {
        set_playback_mode(requires_spectral
            ? PLAYBACK_MODE_SPECTRAL
            : PLAYBACK_MODE_GRANULAR);
      }
      // Monsoon: with quality 1, only Looping delay reads block floating
      // point, and only the other modes read 16-bit mono.
      if (persistent_state_.quality == 1) {
        if (persistent_state_.block_float) {
          set_playback_mode(PLAYBACK_MODE_LOOPING_DELAY);
        } else if (playback_mode_ == PLAYBACK_MODE_LOOPING_DELAY) {
          set_playback_mode(PLAYBACK_MODE_GRANULAR);
        }
      }
      set_quality(persistent_state_.quality);

      // We can force a switch to this mode, and once everything has been
      // initialized for this mode, we continue with the loop to copy the
      // actual buffer data - with all state variables correctly initialized.
      Prepare();
      GetPersistentData(block, &num_blocks);
    }
  }
  
  // We can finally reset the position of the write heads.
  for (int32_t i = 0; i < 2; ++i) {
    if (block_float_active_) {
      buffer_bf_[i].Resync(persistent_state_.write_head[i]);
    } else if (low_fidelity_) {
      buffer_8_[i].Resync(persistent_state_.write_head[i]);
    } else {
      buffer_16_[i].Resync(persistent_state_.write_head[i]);
    }
  }
  parameters_.freeze = true;
  silence_ = false;
  return true;
}

void GranularProcessor::Prepare() {
  bool playback_mode_changed = previous_playback_mode_ != playback_mode_;
  // Monsoon: entering or leaving Looping delay with quality 1 changes the
  // buffer format, so the recording cannot be kept.
  bool block_float =
      block_float_ && playback_mode_ == PLAYBACK_MODE_LOOPING_DELAY;
  bool benign_change = block_float == block_float_active_
    && previous_playback_mode_ != PLAYBACK_MODE_SPECTRAL
    && playback_mode_ != PLAYBACK_MODE_SPECTRAL
    && playback_mode_ != PLAYBACK_MODE_RESONESTOR
    && previous_playback_mode_ != PLAYBACK_MODE_RESONESTOR
    && playback_mode_ != PLAYBACK_MODE_OLIVERB
    && previous_playback_mode_ != PLAYBACK_MODE_OLIVERB
    && previous_playback_mode_ != PLAYBACK_MODE_LAST;
  
  if (!reset_buffers_ && playback_mode_changed && benign_change) {
    ResetFilters();
    shimmer_shifter_.Clear();
    previous_playback_mode_ = playback_mode_;
  }
  
  if ((playback_mode_changed && !benign_change) || reset_buffers_) {
    parameters_.freeze = false;
  }

  if (reset_buffers_ || (playback_mode_changed && !benign_change)) {
    void* buffer[2];
    size_t buffer_size[2];
    void* workspace;
    size_t workspace_size;
    if (num_channels_ == 1) {
      // Large buffer: 120k of sample memory.
      // small buffer: fully allocated to FX workspace.
      buffer[0] = buffer_[0];
      buffer_size[0] = buffer_size_[0];
      buffer[1] = NULL;
      buffer_size[1] = 0;
      workspace = buffer_[1];
      workspace_size = buffer_size_[1];
    } else {
      // Large buffer: 64k of sample memory + FX workspace.
      // small buffer: 64k of sample memory.
      buffer_size[0] = buffer_size[1] = buffer_size_[1];
      buffer[0] = buffer_[0];
      buffer[1] = buffer_[1];
      
      workspace_size = buffer_size_[0] - buffer_size_[1];
      workspace = static_cast<uint8_t*>(buffer[0]) + buffer_size[0];
    }
    float sr = sample_rate();
    block_float_active_ = block_float;

    BufferAllocator allocator(workspace, workspace_size);
    diffuser_.Init(allocator.Allocate<float>(2048));

    uint16_t* reverb_buffer = allocator.Allocate<uint16_t>(16384);
    if (playback_mode_ == PLAYBACK_MODE_OLIVERB) {
      oliverb_.Init(reverb_buffer);
    } else {
      reverb_.Init(reverb_buffer);
    }

    size_t correlator_block_size = (kMaxWSOLASize / 32) + 2;
    uint32_t* correlator_data = allocator.Allocate<uint32_t>(
        correlator_block_size * 3);
    correlator_.Init(
        &correlator_data[0],
        &correlator_data[correlator_block_size]);
    // Monsoon: the shimmer (Looping delay only) shares the correlator's
    // memory, which only Stretch and Oliverb use, and takes the free
    // workspace after it too.
    shimmer_shifter_.Init(
        correlator_data,
        correlator_block_size * 3 * sizeof(uint32_t) + allocator.free());
    
    if (playback_mode_ == PLAYBACK_MODE_SPECTRAL) {
      phase_vocoder_.Init(
          buffer, buffer_size,
          lut_sine_window_4096, 4096,
          num_channels_, resolution(), sr);
    } else if (playback_mode_ == PLAYBACK_MODE_RESONESTOR) {
      float* buf = (float*)buffer[0];
      resonestor_.Init(buf);
    } else {
      for (int32_t i = 0; i < num_channels_; ++i) {
        if (block_float_active_) {
          buffer_bf_[i].Init(buffer[i], buffer_size[i], tail_buffer_[i]);
        } else if (resolution() == 8) {
          buffer_8_[i].Init(
              buffer[i],
              (buffer_size[i]),
              tail_buffer_[i]);
        } else {
          buffer_16_[i].Init(
              buffer[i],
              ((buffer_size[i]) >> 1),
              tail_buffer_[i]);
        }
      }
      int32_t num_grains = (num_channels_ == 1 ? 32 : 26) * \
          (low_fidelity_ ? 20 : 16) >> 4;
      player_.Init(num_channels_, num_grains);
      ws_player_.Init(&correlator_, num_channels_);
      looper_.Init(num_channels_, sr);
    }
    reset_buffers_ = false;
    previous_playback_mode_ = playback_mode_;
  }
  
  if (playback_mode_ == PLAYBACK_MODE_SPECTRAL) {
    phase_vocoder_.Buffer();
  } else if (playback_mode_ == PLAYBACK_MODE_STRETCH ||
             playback_mode_ == PLAYBACK_MODE_OLIVERB) {
    if (resolution() == 8) {
      ws_player_.LoadCorrelator(buffer_8_);
    } else {
      ws_player_.LoadCorrelator(buffer_16_);
    }
    correlator_.EvaluateSomeCandidates();
  }
}

}  // namespace clouds
