// All board- and tuning-specific settings live here.
#pragma once
#include <stdint.h>

// ------------------------------------------------------------------------------------------------------------------
// Pins (RP2040 GPIO numbers)
// ------------------------------------------------------------------------------------------------------------------
#define PIN_PULSES 16        // Comparator output (TLV3201 pin 1), 3.3 V logic. HI = RF above the threshold.
#define PIN_RECOVERED_CLK 17 // Optional debug output, see CFG_RECOVERED_CLK_DEBUG.
#define PIN_BIAS_TEE_EN 18   // Active LOW (P-channel MOSFET). Driven HIGH (= off) unless CFG_BIAS_TEE_ON_AT_BOOT.
#define PIN_LEVEL_PWM 26     // PWM -> 10k -> LEVEL_BIAS node. (GPIO26 = PWM slice 5, channel A.)
#define PIN_LEVEL_BIAS_ADC 27  // ADC1: reads back the filtered LEVEL_BIAS voltage.
#define PIN_RSSI_ADC 28        // ADC2: AD8313 VOUT through the 10k / 1nF low pass.
#define ADC_INPUT_LEVEL_BIAS 1
#define ADC_INPUT_RSSI 2

// The preamble matcher state machines raise one of these GPIOs while they hold a candidate message. They are purely
// INTERNAL signals (a PIO output read back by the other PIO and by the GPIO interrupt), nothing has to be wired to
// them. But the RP2040 needs four real GPIOs that nothing else on your board uses, so pick four free ones. All four
// are required: the matchers pass a token around a ring of exactly four state machines.
#define PIN_DEMOD0 19
#define PIN_DEMOD1 20
#define PIN_DEMOD2 21
#define PIN_DEMOD3 22

#define PIN_STATUS_LED LED_BUILTIN  // Blinks on every valid frame. Set to -1 to disable.

// ------------------------------------------------------------------------------------------------------------------
// Host link (binary protocol, see README / PROTOCOL section). USB serial stays a human readable debug console.
// GPIO4/GPIO5 are UART1 = Serial2 in arduino-pico.
// ------------------------------------------------------------------------------------------------------------------
#define HOST_UART_TX_PIN 4
#define HOST_UART_RX_PIN 5
#define HOST_UART_BAUD 921600
#define HOST_TX_RING_BYTES 8192   // Packets waiting for the UART. When full, new packets are dropped (and counted).
#define HOST_TX_LOW_PRIORITY_RESERVE 2048  // Status/aircraft/bad-frame packets leave this much room for frames.
#define USB_TX_RING_BYTES 8192
#define CFG_DEFAULT_STATUS_INTERVAL_MS 1000

// ------------------------------------------------------------------------------------------------------------------
// Debug / behaviour switches
// ------------------------------------------------------------------------------------------------------------------
#define CFG_BIAS_TEE_ON_AT_BOOT 0     // 1 = power an external active antenna through the bias tee at boot.
#define CFG_RECOVERED_CLK_DEBUG 0     // 1 = GPIO17 is HIGH while a capture is running (scope trigger).
#define CFG_EDGE_COUNTER_ON_CORE1 1   // 1 = core 1 polls the PULSES pin to count comparator transitions.
#define CFG_LEARN_THRESHOLD_AT_BOOT 1 // 1 = start the automatic threshold (trigger level) learning at power up.
#define CFG_STATS_PERIOD_MS 1000
#define CFG_PRINT_FRAMES_DEFAULT 1    // Print every valid frame on USB.
#define CFG_PRINT_BAD_FRAMES_DEFAULT 0  // Also print frames that fail their CRC (noisy, useful when tuning).

namespace cfg {

// ---- Threshold ("trigger level") control, ported from ADSBee --------------------------------------------------
constexpr uint16_t kTLMaxPWMCount = 5000;  // PWM wrap. 144 MHz / 5000 = 28.8 kHz carrier, filtered by 10k / 0.1uF.
constexpr int kVDDMV = 3300;               // ADC full scale and PWM full scale [mV].
constexpr int kTLOffsetMaxMV = 2000;       // LEVEL_BIAS is allowed up to noise floor + this.
constexpr int kTLOffsetMinMV = 0;
// Starting LEVEL_BIAS offset above the noise floor. Because of the 10k / 100k divider into the comparator, the real
// comparator threshold moves by only offset/12 above the average detector voltage (about 25 mV = 1.4 dB for 300).
constexpr int kDefaultTLOffsetMV = 300;
constexpr uint16_t kTLLearningNumCycles = 60;          // Annealing cycles (kTLLearningSecondsPerCycle each).
constexpr uint16_t kTLLearningSecondsPerCycle = 20;
constexpr uint16_t kTLLearningStartTemperatureMV = 1000;
constexpr uint16_t kTLQuickNumCycles = 24;             // 'q' command: ~4 minutes instead of 20.
constexpr uint16_t kTLQuickSecondsPerCycle = 10;
// A cycle with fewer valid frames than this (accepted + candidate together) tells nothing: with no traffic every
// offset "scores" 0 and the original algorithm would random-walk. Such a cycle keeps the accepted offset.
constexpr uint32_t kTLMinFramesPerCycle = 4;

// ---- Noise floor estimation (unchanged from ADSBee) ------------------------------------------------------------
constexpr uint32_t kNoiseFloorADCSampleIntervalMs = 1;
constexpr uint32_t kNoiseFloorDemodGuardUs = 200;
constexpr uint32_t kNoiseFloorMaxHoldMs = 1000;
constexpr uint16_t kNoiseFloorFilterShift = 6;
constexpr uint16_t kNoiseFloorFixedPointShift = 8;
constexpr int32_t kNoiseFloorOutlierMV = 150;
constexpr uint16_t kNoiseFloorMaxConsecutiveOutliers = 32;

// ---- Capture pipeline (unchanged from ADSBee) --------------------------------------------------------------------
constexpr uint32_t kCaptureGuardLongUs = 118;
constexpr uint32_t kCaptureGuardShortUs = 60;
constexpr uint16_t kMidCheckWords = 6;
constexpr uint16_t kMidCheckMinHiSamples = 40;
constexpr int kShortCaptureMinConfidence = 3;
constexpr uint32_t kShortCaptureAlarmDelayUs = 17;
constexpr uint16_t kCaptureQueueDepth = 64;  // Power of two.
constexpr uint16_t kMaxBacklogForOffsetRetry = 4;
constexpr uint16_t kADCReadySpinLimit = 200;

constexpr uint32_t kPreambleMatcherFreqHz = 48000000;
constexpr uint32_t kPulseSamplerFreqHz = 48000000;

// ---- Aircraft table -----------------------------------------------------------------------------------------------
constexpr uint16_t kMaxAircraft = 48;
constexpr uint32_t kAircraftTimeoutMs = 60000;
constexpr uint32_t kCPRPairMaxAgeMs = 10000;

}  // namespace cfg
