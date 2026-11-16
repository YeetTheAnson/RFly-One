// 1090 MHz receive front end: preamble matcher + pulse sampler PIO programs, capture DMA/ISRs, noise floor tracking
// and trigger level (threshold) control. Ported from ADSBee's adsbee.cc, minus MLAT timestamps and the other
// ADSBee peripherals.
#pragma once
#include <stdint.h>

#include "config.h"
#include "mode_s_soft_demod.h"
#include "tl_learner.h"

namespace rx {

constexpr uint16_t kNumDemodSMs = 4;

// One captured message candidate: 12 comparator samples per bit, straight from the pulse sampler.
struct Capture {
    uint32_t samples[mode_s_soft_demod::kCaptureWords];
    uint32_t begin_us;  // time_us_32() when the preamble matched (about 0.5 us before the first data bit).
    int16_t rssi_mv;    // RSSI ADC reading about 43 us into the message.
    uint8_t num_words;
    uint8_t source;  // Matcher / sampler state machine index.
};

// Cumulative counters. Written from ISRs (or core 1 for the edge counters), read by the main loop.
struct Counters {
    volatile uint32_t preamble_matches = 0;   // Rising edge on a demod pin: a preamble was matched.
    volatile uint32_t stale_edges = 0;        // Demod interrupt arrived after the capture was already gone.
    volatile uint32_t guard_drops = 0;        // Matched on the data pulses of a message another SM is capturing.
    volatile uint32_t noise_drops = 0;        // Mid-message check: too few HI samples, matcher fired on noise.
    volatile uint32_t no_timestamp_drops = 0;
    volatile uint32_t captures_long = 0;      // 112-bit capture completed.
    volatile uint32_t captures_short = 0;     // Ended early as a 56-bit message.
    volatile uint32_t queue_overflows = 0;
    volatile uint32_t edges_rise = 0;         // PULSES rising edges (core 1 poller).
    volatile uint32_t edges_fall = 0;         // PULSES falling edges.
    volatile uint32_t max_queue_depth = 0;
    volatile uint32_t noise_samples_accepted = 0;
    volatile uint32_t noise_samples_rejected = 0;
};

extern Counters counters;

bool Init();     // Call once from setup(). Returns false (and prints why) if the PIO state machines are not free.
void Update();   // Call every loop(): noise floor, threshold PWM, status LED.
void LoopCore1EdgeCounter();  // Never returns. Call from loop1().

// Capture queue (ISR -> main loop).
const Capture* PeekCapture();
void PopCapture();
uint16_t CaptureQueueLength();

// Threshold / noise floor.
int NoiseFloorMilliVolts();
int TLOffsetMilliVolts();
int TLTargetMilliVolts();       // What the PWM is told to produce: noise floor + offset.
int ReadLevelBiasMilliVolts();  // What the LEVEL_BIAS ADC actually measures right now.
bool SetTLOffsetMilliVolts(int offset_mv);  // Stops learning.
void StartTLLearning(bool quick);
void StopTLLearning();
void TLLearningTick(uint32_t valid_frames_this_second);  // Call once per second with the valid frame count.
const TLLearner& Learner();
int LastRssiMilliVolts();

void SetBiasTee(bool on);
bool BiasTeeOn();
void FlashStatusLED();

// Conversions with the ADSBee calibration (see rssi.h). These are not calibrated for a TQP3M9036 front end.
int MilliVoltsTodBm(int mv);
int PacketdBm(int rssi_mv);

}  // namespace rx
