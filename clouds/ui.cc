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
// User interface.

#include "clouds/ui.h"

#include <cstdlib>

#include "stmlib/system/system_clock.h"

#include "clouds/dsp/granular_processor.h"
#include "clouds/cv_scaler.h"
#include "clouds/meter.h"

namespace clouds {

const int32_t kLongPressDuration = 1000;
const int32_t kVeryLongPressDuration = 2500;
const uint8_t kModeAndWrite = (1 << SWITCH_MODE) | (1 << SWITCH_WRITE);
// Monsoon: how long the LEDs show the ping-pong just switched, and how long
// it must stay unchanged before it is saved (each save writes the flash).
const uint32_t kPingPongDisplayDuration = 1500;
// Monsoon: Looping delay. Held, Write makes the delay times slide when
// POSITION or DENSITY move. Letting go then does not switch the ping-pong if
// one of them has moved by more than kWriteMoved (out of 256). They include
// their CV inputs, which may never rest, so a tap shorter than
// kWriteTapDuration always switches it.
const int32_t kWriteTapDuration = 300;
const int32_t kWriteMoved = 2;
// How long a slide may go on after Write was let go, in steps of 4 ms: enough
// for it to arrive.
const uint8_t kSlideRemaining = 1000 / 4;
// How long the Freeze LED blinks on each delay clock tick, in ms (LEDs are
// repainted once per ms). The processor stops ticking for periods under
// 60 ms, so a blink never covers more than half a period.
const uint8_t kDelayFlashDuration = 30;

using namespace stmlib;

void Ui::Init(
    Settings* settings,
    CvScaler* cv_scaler,
    GranularProcessor* processor,
    Meter* meter) {
  settings_ = settings;
  cv_scaler_ = cv_scaler;
  leds_.Init();
  switches_.Init();
  
  processor_ = processor;
  meter_ = meter;
  mode_ = UI_MODE_SPLASH;
  held_for_gesture_ = 0;
  delay_clock_ticks_ = processor_->delay_clock_ticks();
  delay_flash_remaining_ = 0;
  linked_ = false;
  link_light_remaining_ = 0;
  slide_remaining_ = 0;

  const State& state = settings_->state();
  
  processor_->set_quality(state.quality & 3);
  processor_->set_playback_mode(
      static_cast<PlaybackMode>(state.playback_mode % PLAYBACK_MODE_LAST));
  processor_->set_shimmer_feed(
      static_cast<ShimmerFeed>(state.shimmer_feed % SHIMMER_FEED_LAST));
  processor_->set_ping_pong(state.ping_pong & 1);
  
  if (switches_.pressed_immediate(SWITCH_WRITE)) {
    mode_ = UI_MODE_CALIBRATION_1;
    held_for_gesture_ = 1 << SWITCH_WRITE;
  }
}

void Ui::SaveState() {
  State* state = settings_->mutable_state();
  state->quality = processor_->quality();
  state->playback_mode = processor_->playback_mode();
  state->shimmer_feed = processor_->shimmer_feed();
  state->ping_pong = processor_->ping_pong();
  settings_->Save();
}

void Ui::Poll() {
  system_clock.Tick();
  switches_.Debounce();
  
  for (uint8_t i = 0; i < kNumSwitches; ++i) {
    const uint8_t bit = 1 << i;
    if (switches_.just_pressed(i)) {
      // Monsoon: Mode and Write pressed together, for the playback-mode menu
      // (see OnSwitchPressed()). Upstream ignored the next two releases, but
      // held for a second the switches send other events, and the count was
      // left over to swallow later presses. Now both switches are held for
      // the gesture: neither sends anything more until it is let go.
      if ((bit & kModeAndWrite) && switches_.pressed_immediate(
              i == SWITCH_MODE ? SWITCH_WRITE : SWITCH_MODE)) {
        held_for_gesture_ |= kModeAndWrite;
      }
      if (i == SWITCH_WRITE) {
        write_position_ = cv_scaler_->adc_value(ADC_POSITION_POTENTIOMETER_CV);
        write_density_ = cv_scaler_->adc_value(ADC_DENSITY_POTENTIOMETER_CV);
      }
      queue_.AddEvent(CONTROL_SWITCH, i, 0);
      press_time_[i] = system_clock.milliseconds();
      long_press_time_[i] = system_clock.milliseconds();
    }
    if (held_for_gesture_ & bit) {
      press_time_[i] = 0;
      long_press_time_[i] = 0;
      // Still in use: the menu, which closes after 3 s without events,
      // counts from the release (the events of the hold used to delay it).
      queue_.Touch();
      // Let go: the debounced state no longer reads pressed, nor the pin
      // (which a switch pressed at the same time reads first).
      if (!switches_.pressed(i) && !switches_.pressed_immediate(i)) {
        held_for_gesture_ &= ~bit;
      }
      continue;
    }
    if (switches_.pressed(i) && press_time_[i] != 0) {
      int32_t pressed_time = system_clock.milliseconds() - press_time_[i];
      if (pressed_time > kLongPressDuration) {
        queue_.AddEvent(CONTROL_SWITCH, i, pressed_time);
        press_time_[i] = 0;
      }
    }
    if (switches_.pressed(i) && long_press_time_[i] != 0) {
      int32_t pressed_time = system_clock.milliseconds() - long_press_time_[i];
      if (pressed_time > kVeryLongPressDuration) {
        queue_.AddEvent(CONTROL_SWITCH, i, pressed_time);
        long_press_time_[i] = 0;
      }
    }
    
    if (switches_.released(i) && press_time_[i] != 0) {
      queue_.AddEvent(
          CONTROL_SWITCH,
          i,
          system_clock.milliseconds() - press_time_[i] + 1);
      press_time_[i] = 0;
    }
  }

  // Monsoon: while Write is held the Looping delay times slide, otherwise
  // they jump.
  DelayMove delay_move = DELAY_MOVE_JUMP;
  if (switches_.pressed(SWITCH_WRITE) &&
      !(held_for_gesture_ & (1 << SWITCH_WRITE))) {
    delay_move = DELAY_MOVE_SLIDE;
    slide_remaining_ = kSlideRemaining;
  } else if (slide_remaining_) {
    delay_move = DELAY_MOVE_FINISH_SLIDE;
    if ((system_clock.milliseconds() & 3) == 0) {
      --slide_remaining_;
    }
  }
  processor_->set_delay_move(delay_move);

  PaintLeds();
}

void Ui::PaintLeds() {
  leds_.Clear();
  uint32_t clock = system_clock.milliseconds();
  bool blink = (clock & 127) > 64;
  bool flash = (clock & 511) < 16;
  uint8_t fade = clock >> 1;
  fade = fade <= 127 ? (fade << 1) : 255 - (fade << 1);
  fade = static_cast<uint16_t>(fade) * fade >> 8;
  switch (mode_) {
    case UI_MODE_SPLASH:
      {
        uint8_t index = ((clock >> 8) + 1) & 3;
        uint8_t fade = (clock >> 2);
        fade = fade <= 127 ? (fade << 1) : 255 - (fade << 1);
        leds_.set_intensity(3 - index, fade);
      }
      break;
      
    case UI_MODE_VU_METER:
      leds_.PaintBar(lut_db[meter_->peak() >> 7]);
      break;

    case UI_MODE_BLEND_METER:
      leds_.set_intensity(0, cv_scaler_->previous_dry_wet * 255.0f);
      leds_.set_intensity(1, cv_scaler_->previous_stereo * 255.0f);
      leds_.set_intensity(2, cv_scaler_->previous_feedback * 255.0f);
      leds_.set_intensity(3, cv_scaler_->previous_reverb * 255.0f);

      break;
    
    case UI_MODE_QUALITY:
      leds_.set_status(processor_->quality(), 255, 0);
      break;
      
    case UI_MODE_PLAYBACK_MODE:
      if (blink) {
        for (int i=0; i<4; i++)
          leds_.set_status(i, 0, 0);
      } else if (processor_->playback_mode() < 4) {      
        leds_.set_status(processor_->playback_mode(),
                         128 + (fade >> 1),
                         255 - (fade >> 1));
      } else {
        for (int i=0; i<4; i++)
          leds_.set_status(i, 128 + (fade >> 1), 255 - (fade >> 1));
        leds_.set_status(processor_->playback_mode() & 3, 0, 0);
      }
      
      break;
      
    case UI_MODE_LOAD:
      leds_.set_status(load_save_location_, 0, blink ? 255 : 0);
      break;

    case UI_MODE_SAVE:
      leds_.set_status(load_save_location_, blink ? 255 : 0, 0);
      break;
    
    case UI_MODE_SAVING:
      leds_.set_status(load_save_location_, 255, 0);
      break;
      
    case UI_MODE_CALIBRATION_1:
      leds_.set_status(0, blink ? 255 : 0, blink ? 255 : 0);
      leds_.set_status(1, blink ? 255 : 0, blink ? 255 : 0);
      leds_.set_status(2, 0, 0);
      leds_.set_status(3, 0, 0);
      break;

    case UI_MODE_CALIBRATION_2:
      leds_.set_status(0, blink ? 255 : 0, blink ? 255 : 0);
      leds_.set_status(1, blink ? 255 : 0, blink ? 255 : 0);
      leds_.set_status(2, blink ? 255 : 0, blink ? 255 : 0);
      leds_.set_status(3, blink ? 255 : 0, blink ? 255 : 0);
      break;
      
    case UI_MODE_SHIMMER:
      // One green LED per type: 1 = shimmer fed by the input, 2 = shimmer
      // fed back from the reverb.
      leds_.set_status(processor_->shimmer_feed(), 0, 255);
      break;

    case UI_MODE_PING_PONG:
      // Monsoon: the two outer LEDs green = ping-pong, the two inner ones
      // green = normal.
      if (processor_->ping_pong()) {
        leds_.set_status(0, 0, 255);
        leds_.set_status(3, 0, 255);
      } else {
        leds_.set_status(1, 0, 255);
        leds_.set_status(2, 0, 255);
      }
      break;

    case UI_MODE_PANIC:
      leds_.set_status(0, 255, 0);
      leds_.set_status(1, 255, 0);
      leds_.set_status(2, 255, 0);
      leds_.set_status(3, 255, 0);
      break;
      
    default:
      break;
  }

  // Rack Link: the four LEDs green for a second when the link is found.
  const bool linked = cv_scaler_->linked();
  if (linked && !linked_) link_light_remaining_ = 1000;
  linked_ = linked;
  if (link_light_remaining_) {
    --link_light_remaining_;
    if (mode_ == UI_MODE_VU_METER || mode_ == UI_MODE_BLEND_METER ||
       mode_ == UI_MODE_SPLASH) {
      for (uint8_t i = 0; i < 4; ++i) leds_.set_status(i, 0, 255);
    }
  }

  // Delay clock: in Looping delay mode, the Freeze LED blinks once per delay
  // time (once per loop when frozen). Each blink inverts the LED: a short
  // flash on while running (LED off), a short gap while frozen (LED on).
  const uint16_t delay_clock_ticks = processor_->delay_clock_ticks();
  if (delay_clock_ticks != delay_clock_ticks_) {
    delay_clock_ticks_ = delay_clock_ticks;
    delay_flash_remaining_ = kDelayFlashDuration;
  }
  bool delay_blink = false;
  if (delay_flash_remaining_) {
    --delay_flash_remaining_;
    delay_blink = processor_->playback_mode() == PLAYBACK_MODE_LOOPING_DELAY;
  }

  bool freeze = processor_->frozen();
  if (delay_blink) {
    freeze = !freeze;  // wins over the reverse flicker if they coincide
  } else if (processor_->reversed()) {
    freeze ^= flash;
  }
  leds_.set_freeze(freeze);
  if (processor_->bypass()) {
    leds_.PaintBar(lut_db[meter_->peak() >> 7]);
    leds_.set_freeze(true);
  }
  
  leds_.Write();
}

void Ui::FlushEvents() {
  queue_.Flush();
}

void Ui::OnSwitchPressed(const Event& e) {
  // double press -> feature switch mode. Monsoon: as Poll() saw it, when it
  // made Mode and Write quiet for the gesture.
  if (e.control_id != SWITCH_FREEZE &&
      (held_for_gesture_ & kModeAndWrite) == kModeAndWrite) {
    mode_ = UI_MODE_PLAYBACK_MODE;
  }
}

void Ui::CalibrateC1() {
  cv_scaler_->CalibrateC1();
  cv_scaler_->CalibrateOffsets();
  mode_ = UI_MODE_CALIBRATION_2;
}

void Ui::CalibrateC3() {
  bool success = cv_scaler_->CalibrateC3();
  if (success) {
    settings_->Save();
    mode_ = UI_MODE_VU_METER;
  } else {
    mode_ = UI_MODE_PANIC;
  }
}

void Ui::OnSwitchReleased(const Event& e) {

  switch (e.control_id) {
    case SWITCH_FREEZE:
      if (e.data >= kVeryLongPressDuration) {
        // Monsoon: holding Freeze for 2.5 s picks the next shimmer type
        // (Looping delay). Poll always sends the 1 s event first, and it
        // toggled reverse: undo that.
        processor_->ToggleReverse();
        processor_->set_shimmer_feed(static_cast<ShimmerFeed>(
            (processor_->shimmer_feed() + 1) % SHIMMER_FEED_LAST));
        mode_ = UI_MODE_SHIMMER;
        SaveState();
      } else if (e.data >= kLongPressDuration) {
        processor_->ToggleReverse();
      } else {
        processor_->ToggleFreeze();
      }
      break;

    case SWITCH_MODE:
      if (e.data >= kVeryLongPressDuration) {
        mode_ = UI_MODE_PLAYBACK_MODE;
      } else if (e.data >= kLongPressDuration) {
        if (mode_ == UI_MODE_QUALITY) {
          mode_ = UI_MODE_VU_METER;
        } else {
          mode_ = UI_MODE_QUALITY;
        }
      } else if (mode_ == UI_MODE_VU_METER) {
        mode_ = UI_MODE_BLEND_METER;
      } else if (mode_ == UI_MODE_QUALITY) {
        processor_->set_quality((processor_->quality() + 1) & 3);
        SaveState();
      } else if (mode_ == UI_MODE_PLAYBACK_MODE) {
        uint8_t mode = processor_->playback_mode() == 0 ?
          PLAYBACK_MODE_LAST-1 :
          processor_->playback_mode() - 1;
        processor_->set_playback_mode(static_cast<PlaybackMode>(mode));
        SaveState();
      } else if (mode_ == UI_MODE_SAVE || mode_ == UI_MODE_LOAD) {
        load_save_location_ = (load_save_location_ + 1) & 3;
      } else {
        mode_ = UI_MODE_VU_METER;
      }
      break;

    case SWITCH_WRITE:
      if (mode_ == UI_MODE_CALIBRATION_1) {
        CalibrateC1();
      } else if (mode_ == UI_MODE_CALIBRATION_2) {
        CalibrateC3();
      } else if (e.data >= kLongPressDuration &&
          processor_->playback_mode() == PLAYBACK_MODE_LOOPING_DELAY) {
        // Monsoon: in Looping delay Write is held to slide the delay times
        // (see Poll()), so holding it does nothing else: no Save.
      } else if (mode_ == UI_MODE_SAVE) {
        // Get pointers on data chunks to save.
        PersistentBlock blocks[4];
        size_t num_blocks = 0;
        
        mode_ = UI_MODE_SAVING;
        // Silence the processor during the long erase/write.
        processor_->set_silence(true);
        system_clock.Delay(5);
        processor_->PreparePersistentData();
        processor_->GetPersistentData(blocks, &num_blocks);
        settings_->SaveSampleMemory(load_save_location_, blocks, num_blocks);
        processor_->set_silence(false);
        load_save_location_ = (load_save_location_ + 1) & 3;
        mode_ = UI_MODE_VU_METER;
      } else if (mode_ == UI_MODE_LOAD) {
        processor_->LoadPersistentData(settings_->sample_flash_data(
            load_save_location_));
        load_save_location_ = (load_save_location_ + 1) & 3;
        mode_ = UI_MODE_VU_METER;
      } else if (mode_ == UI_MODE_PLAYBACK_MODE) {
        uint8_t mode = (processor_->playback_mode() + 1) % PLAYBACK_MODE_LAST;
        processor_->set_playback_mode(static_cast<PlaybackMode>(mode));
        SaveState();
      } else if (e.data >= kLongPressDuration) {
        mode_ = UI_MODE_SAVE;
      } else if (processor_->playback_mode() == PLAYBACK_MODE_LOOPING_DELAY) {
        // Monsoon: in Looping delay a short press switches the ping-pong
        // (saved once left alone, see DoEvents()), unless it was used to
        // slide the delay times. Saves are loaded from Granular or Stretch:
        // Looping delay then keeps the recording.
        const int32_t position = cv_scaler_->adc_value(
            ADC_POSITION_POTENTIOMETER_CV) - write_position_;
        const int32_t density = cv_scaler_->adc_value(
            ADC_DENSITY_POTENTIOMETER_CV) - write_density_;
        if (e.data <= kWriteTapDuration ||
            (abs(position) <= kWriteMoved && abs(density) <= kWriteMoved)) {
          processor_->set_ping_pong(!processor_->ping_pong());
          mode_ = UI_MODE_PING_PONG;
        }
      } else {
        mode_ = UI_MODE_LOAD;
      }
      break;
  }
}

void Ui::DoEvents() {
  while (queue_.available()) {
    Event e = queue_.PullEvent();
    if (e.control_type == CONTROL_SWITCH) {
      // Monsoon: no Mode-held-with-Write handshake any more. The double
      // press already opened the menu, and Poll() keeps both switches quiet
      // until they are let go.
      if (e.data == 0) {
        OnSwitchPressed(e);
      } else {
        OnSwitchReleased(e);
      }
    }
  }
  
  if (queue_.idle_time() > 1000 && mode_ == UI_MODE_PANIC) {
    queue_.Touch();
    mode_ = UI_MODE_VU_METER;
  }
  
  if (queue_.idle_time() > kPingPongDisplayDuration) {
    if (mode_ == UI_MODE_PING_PONG) {
      mode_ = UI_MODE_VU_METER;
    }
    if ((settings_->state().ping_pong & 1) != processor_->ping_pong()) {
      SaveState();
    }
  }

  if (queue_.idle_time() > 3000) {
    queue_.Touch();
    if (mode_ == UI_MODE_QUALITY || mode_ == UI_MODE_SHIMMER ||
        mode_ == UI_MODE_PLAYBACK_MODE || mode_ == UI_MODE_SAVE ||
        mode_ == UI_MODE_LOAD ||
        mode_ == UI_MODE_SPLASH) {
      mode_ = UI_MODE_VU_METER;
    }
  }
}

uint8_t Ui::HandleFactoryTestingRequest(uint8_t command) {
  uint8_t argument = command & 0x1f;
  command = command >> 5;
  uint8_t reply = 0;
  switch (command) {
    case FACTORY_TESTING_READ_POT:
    case FACTORY_TESTING_READ_CV:
      reply = cv_scaler_->adc_value(argument);
      break;
      
    case FACTORY_TESTING_READ_GATE:
      if (argument <= 2) {
        return switches_.pressed(argument);
      } else {
        return cv_scaler_->gate(argument - 3);
      }
      break;
      
    case FACTORY_TESTING_SET_BYPASS:
      processor_->set_bypass(argument);
      break;
      
    case FACTORY_TESTING_CALIBRATE:
      if (argument == 0) {
        mode_ = UI_MODE_CALIBRATION_1;
      } else if (argument == 1) {
        CalibrateC1();
      } else {
        CalibrateC3();
        SaveState();
      }
      break;
  }
  return reply;
}

}  // namespace clouds
