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
// Circular buffer storing audio samples.

#ifndef CLOUDS_DSP_AUDIO_BUFFER_H_
#define CLOUDS_DSP_AUDIO_BUFFER_H_

#include <algorithm>

#include "stmlib/stmlib.h"

#include "stmlib/dsp/dsp.h"
#include "stmlib/utils/dsp.h"

#include "clouds/dsp/mu_law.h"

const int32_t kCrossFadeSize = 256;
const int32_t kInterpolationTail = 8;

// Monsoon: RESOLUTION_10_BIT_BLOCK_FLOAT stores each block of 32 samples in
// 41 bytes: a byte holding the right shift (0 to 7) the whole block shares,
// then 32 10-bit mantissas packed LSB first. The shift comes from the
// block's loudest sample, so quiet blocks keep all 16 bits and loud ones
// lose only what their own level covers. 10.25 bits a sample instead of 16.
const int32_t kBlockFloatSize = 32;
const int32_t kBlockFloatBytes = 41;

namespace clouds {

enum Resolution {
  RESOLUTION_16_BIT,
  RESOLUTION_8_BIT,
  RESOLUTION_8_BIT_DITHERED,
  RESOLUTION_8_BIT_MU_LAW,
  RESOLUTION_10_BIT_BLOCK_FLOAT,  // Monsoon: see kBlockFloatSize
};

enum InterpolationMethod {
  INTERPOLATION_ZOH,
  INTERPOLATION_LINEAR,
  INTERPOLATION_HERMITE
};

template<Resolution resolution>
class AudioBuffer {
 public:
  AudioBuffer() { }
  ~AudioBuffer() { }
  
  void Init(
      void* buffer,
      int32_t size,
      int16_t* tail_buffer) {
    s16_ = static_cast<int16_t*>(buffer);
    s8_ = static_cast<int8_t*>(buffer);
    size_ = size - kInterpolationTail;
    write_head_ = 0;
    quantization_error_ = 0.0f;
    crossfade_counter_ = 0;
    if (resolution == RESOLUTION_10_BIT_BLOCK_FLOAT) {
      // Here size is in bytes. One block past the end repeats block 0, so
      // interpolation can read past the last sample without wrapping.
      size_ = (size / kBlockFloatBytes - 1) * kBlockFloatSize;
      std::fill(&s8_[0], &s8_[size], 0);
    } else if (resolution == RESOLUTION_16_BIT) {
      std::fill(&s16_[0], &s16_[size], 0);
    } else {
      std::fill(
          &s8_[0],
          &s8_[size],
          resolution == RESOLUTION_8_BIT_MU_LAW ? 127 : 0);
    }
    tail_ = tail_buffer;
  }
  
  inline void Resync(int32_t head) {
    write_head_ = resolution == RESOLUTION_10_BIT_BLOCK_FLOAT
        ? head - head % kBlockFloatSize
        : head;
    crossfade_counter_ = 0;
  }
  
  inline void Write(float in) {
    if (resolution == RESOLUTION_16_BIT) {
      s16_[write_head_] = stmlib::Clip16(
            static_cast<int32_t>(in * 32768.0f));
    } else if (resolution == RESOLUTION_8_BIT_DITHERED) {
      float sample = in * 127.0f;
      sample += quantization_error_;
      int32_t quantized = static_cast<int32_t>(sample);
      if (quantized < -127) quantized = -127;
      else if (quantized > 127) quantized = 127;
      quantization_error_ = sample - static_cast<float>(in);
      s8_[write_head_] = quantized;
    } else if (resolution == RESOLUTION_8_BIT_MU_LAW) {
      int16_t sample = stmlib::Clip16(static_cast<int32_t>(in * 32768.0f));
      s8_[write_head_] = Lin2MuLaw(sample);
    } else {
      s8_[write_head_] = static_cast<int8_t>(
          stmlib::Clip16(in * 32768.0f) >> 8);
    }
    
    if (resolution == RESOLUTION_16_BIT) {
      if (write_head_ < kInterpolationTail) {
        s16_[write_head_ + size_] = s16_[write_head_];
      }
    } else {
      if (write_head_ < kInterpolationTail) {
        s8_[write_head_ + size_] = s8_[write_head_];
      }
    }
    ++write_head_;
    if (write_head_ >= size_) {
      write_head_ = 0;
    }
  }
  
  inline void WriteFade(
      const float* in,
      int32_t size,
      int32_t stride,
      bool write) {
    if (!write) {
      // Continue recording samples to have something to crossfade with
      // when recording resumes.
      if (crossfade_counter_ < kCrossFadeSize) {
        while (size--) {
          if (crossfade_counter_ < kCrossFadeSize) {
            tail_[crossfade_counter_++] = stmlib::Clip16(
                static_cast<int32_t>(*in * 32767.0f));
            in += stride;
          }
        }
      }
    } else if (resolution == RESOLUTION_10_BIT_BLOCK_FLOAT) {
      WriteBlockFloat(in, size, stride);
    } else if (write && !crossfade_counter_ && 
        resolution == RESOLUTION_16_BIT &&
        write_head_ >= kInterpolationTail && write_head_ < (size_ - size)) {
      // Fast write routine for the most common case.
      while (size--) {
        s16_[write_head_] = stmlib::Clip16(
            static_cast<int32_t>(*in * 32767.0f));
        ++write_head_;
        in += stride;
      }
    } else {
      while (size--) {
        Write(CrossfadeTail(*in));
        in += stride;
      }
    }
  }
  
  inline void Write(const float* in, int32_t size, int32_t stride) {
    if (resolution == RESOLUTION_16_BIT
        && write_head_ >= kInterpolationTail && write_head_ < (size_ - size)) {
      // Fast write routine for the most common case.
      while (size--) {
        s16_[write_head_] = stmlib::Clip16(
            static_cast<int32_t>(*in * 32768.0f));
        ++write_head_;
        in += stride;
      }
    } else {
      while (size--) {
        Write(*in);
        in += stride;
      }
    }
  }
  
  template<InterpolationMethod method>
  inline float Read(int32_t integral, uint16_t fractional) const {
    if (method == INTERPOLATION_ZOH) {
      return ReadZOH(integral, fractional);
    } else if (method == INTERPOLATION_LINEAR) {
      return ReadLinear(integral, fractional);
    } else if (method == INTERPOLATION_HERMITE) {
      return ReadHermite(integral, fractional);
    }
  }
  
  inline float ReadZOH(int32_t integral, uint16_t fractional) const {
    if (integral >= size_) {
      integral -= size_;
    }
    
    float x0, scale;
    if (resolution == RESOLUTION_16_BIT) {
      x0 = s16_[integral];
      scale = 1.0f / 32768.0f;
    } else if (resolution == RESOLUTION_10_BIT_BLOCK_FLOAT) {
      x0 = ReadBlockFloat(integral);
      scale = 1.0f / 32768.0f;
    } else if (resolution == RESOLUTION_8_BIT_MU_LAW) {
      x0 = MuLaw2Lin(s8_[integral]);
      scale = 1.0f / 32768.0f;
    } else {
      x0 = s8_[integral];
      scale = 1.0f / 128.0f;
    }
    return x0 * scale;
  }
  
  inline float ReadLinear(int32_t integral, uint16_t fractional) const {
    if (integral >= size_) {
      integral -= size_;
    }
    
    // assert(integral >= 0 && integral < size_);
    
    float x0, x1, scale;
    float t = static_cast<float>(fractional) / 65536.0f;
    if (resolution == RESOLUTION_16_BIT) {
      x0 = s16_[integral];
      x1 = s16_[integral + 1];
      scale = 1.0f / 32768.0f;
    } else if (resolution == RESOLUTION_10_BIT_BLOCK_FLOAT) {
      x0 = ReadBlockFloat(integral);
      x1 = ReadBlockFloat(integral + 1);
      scale = 1.0f / 32768.0f;
    } else if (resolution == RESOLUTION_8_BIT_MU_LAW) {
      x0 = MuLaw2Lin(s8_[integral]);
      x1 = MuLaw2Lin(s8_[integral + 1]);
      scale = 1.0f / 32768.0f;
    } else {
      x0 = s8_[integral];
      x1 = s8_[integral + 1];
      scale = 1.0f / 128.0f;
    }
    return (x0 + (x1 - x0) * t) * scale;
  }
  
  inline float ReadHermite(int32_t integral, uint16_t fractional) const {
    if (integral >= size_) {
      integral -= size_;
    }
    
    // assert(integral >= 0 && integral < size_);
    
    float xm1, x0, x1, x2, scale;
    float t = static_cast<float>(fractional) / 65536.0f;
    
    if (resolution == RESOLUTION_16_BIT) {
      xm1 = s16_[integral];
      x0 = s16_[integral + 1];
      x1 = s16_[integral + 2];
      x2 = s16_[integral + 3];
      scale = 1.0f / 32768.0f;
    } else if (resolution == RESOLUTION_10_BIT_BLOCK_FLOAT) {
      const uint32_t i = static_cast<uint32_t>(integral);
      const uint32_t first = i % kBlockFloatSize;
      if (first <= kBlockFloatSize - 4) {
        // The 4 samples are in one block: its exponent goes into |scale|
        // (a power of 2, so the result is the same).
        const uint8_t* block = block_float_data(i / kBlockFloatSize);
        const uint32_t bit = first * 10;
        xm1 = BlockFloatMantissa(block, bit);
        x0 = BlockFloatMantissa(block, bit + 10);
        x1 = BlockFloatMantissa(block, bit + 20);
        x2 = BlockFloatMantissa(block, bit + 30);
        scale = static_cast<float>(1 << block[0]) / 32768.0f;
      } else {
        xm1 = ReadBlockFloat(integral);
        x0 = ReadBlockFloat(integral + 1);
        x1 = ReadBlockFloat(integral + 2);
        x2 = ReadBlockFloat(integral + 3);
        scale = 1.0f / 32768.0f;
      }
    } else if (resolution == RESOLUTION_8_BIT_MU_LAW) {
      xm1 = MuLaw2Lin(s8_[integral]);
      x0 = MuLaw2Lin(s8_[integral + 1]);
      x1 = MuLaw2Lin(s8_[integral + 2]);
      x2 = MuLaw2Lin(s8_[integral + 3]);
      scale = 1.0f / 32768.0f;
    } else {
      xm1 = s8_[integral];
      x0 = s8_[integral + 1];
      x1 = s8_[integral + 2];
      x2 = s8_[integral + 3];
      scale = 1.0f / 128.0f;
    }
    
    // Laurent de Soras's Hermite interpolator.
    const float c = (x1 - xm1) * 0.5f;
    const float v = x0 - x1;
    const float w = c + v;
    const float a = w + v + (x2 - x0) * 0.5f;
    const float b_neg = w + a;
    return ((((a * t) - b_neg) * t + c) * t + x0) * scale;
  }
  
  inline int32_t size() const { return size_; }
  inline int32_t head() const { return write_head_; }
  
 private:
  inline uint8_t* block_float_data(int32_t block) const {
    return reinterpret_cast<uint8_t*>(s8_) + block * kBlockFloatBytes;
  }

  // The 10-bit mantissa that starts |bit| bits into |block|'s samples.
  static inline int32_t BlockFloatMantissa(const uint8_t* block,
                                           uint32_t bit) {
    const uint8_t* p = block + 1 + bit / 8;
    const uint32_t word = p[0] | (static_cast<uint32_t>(p[1]) << 8);
    // Move the field's top bit to bit 31, then shift back with the sign.
    return static_cast<int32_t>(word << (22 - bit % 8)) >> 22;
  }

  // Sample index (0 to size_ + 31) to its 16-bit value.
  inline int32_t ReadBlockFloat(int32_t index) const {
    const uint32_t i = static_cast<uint32_t>(index);
    const uint8_t* block = block_float_data(i / kBlockFloatSize);
    return BlockFloatMantissa(block, (i % kBlockFloatSize) * 10) *
        (1 << block[0]);
  }

  // The sample to record: while a crossfade is pending (see WriteFade()),
  // faded from the saved tail of the old recording into |sample|.
  inline float CrossfadeTail(float sample) {
    if (crossfade_counter_) {
      --crossfade_counter_;
      float tail_sample = tail_[kCrossFadeSize - crossfade_counter_];
      float gain = crossfade_counter_ * (1.0f / float(kCrossFadeSize));
      sample += (tail_sample / 32768.0f - sample) * gain;
    }
    return sample;
  }

  void DecodeBlock(int32_t block, int16_t* s) const {
    for (int32_t i = 0; i < kBlockFloatSize; ++i) {
      s[i] = stmlib::Clip16(ReadBlockFloat(block * kBlockFloatSize + i));
    }
  }

  void EncodeBlock(int32_t block, const int16_t* s) {
    int32_t peak = 0;
    for (int32_t i = 0; i < kBlockFloatSize; ++i) {
      const int32_t x = s[i];
      peak = std::max(peak, x < 0 ? -x : x);
    }
    // Smallest shift that keeps the loudest sample, rounded, within 10 bits.
    int32_t shift = 0;
    while (((peak + ((1 << shift) >> 1)) >> shift) > 511) {
      ++shift;
    }
    const int32_t half = (1 << shift) >> 1;
    uint8_t* data = block_float_data(block);
    uint8_t* p = data + 1;
    uint32_t bits = 0;
    int32_t num_bits = 0;
    data[0] = shift;
    for (int32_t i = 0; i < kBlockFloatSize; ++i) {
      int32_t mantissa = (s[i] + half) >> shift;
      CONSTRAIN(mantissa, -512, 511);
      bits |= static_cast<uint32_t>(mantissa & 0x3ff) << num_bits;
      num_bits += 10;
      while (num_bits >= 8) {
        *p++ = bits;
        bits >>= 8;
        num_bits -= 8;
      }
    }
    if (block == 0) {
      std::copy(data, data + kBlockFloatBytes,
                block_float_data(size_ / kBlockFloatSize));
    }
  }

  // Encodes whole blocks. A write that starts or ends inside a block keeps
  // the block's other samples (the processor always writes 32 samples from
  // a block start, so it never needs to). Not inlined, so the 64-byte block
  // is off the stack again while the looper reads (only ~1.4 KB is free).
  __attribute__((noinline))
  void WriteBlockFloat(const float* in, int32_t size, int32_t stride) {
    while (size > 0) {
      const int32_t block = write_head_ / kBlockFloatSize;
      const int32_t start = write_head_ % kBlockFloatSize;
      const int32_t n = std::min(size, kBlockFloatSize - start);
      int16_t s[kBlockFloatSize];
      if (n != kBlockFloatSize) {
        DecodeBlock(block, s);
      }
      for (int32_t i = start; i < start + n; ++i) {
        const float sample = CrossfadeTail(*in);
        s[i] = stmlib::Clip16(static_cast<int32_t>(sample * 32768.0f));
        in += stride;
      }
      EncodeBlock(block, s);
      write_head_ += n;
      if (write_head_ >= size_) {
        write_head_ = 0;
      }
      size -= n;
    }
  }

  int16_t* s16_;
  int8_t* s8_;
  
  float quantization_error_;
  
  int16_t tail_ptr_;

  int32_t size_;
  int32_t write_head_;
  
  int16_t* tail_;
  int32_t crossfade_counter_;
  
  DISALLOW_COPY_AND_ASSIGN(AudioBuffer);
};

}  // namespace clouds

#endif  // CLOUDS_DSP_AUDIO_BUFFER_H_
