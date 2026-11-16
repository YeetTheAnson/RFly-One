#include "receiver.h"

#include <Arduino.h>
#include <string.h>

#include "capture_pio.h"
#include "hardware/adc.h"
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/pio.h"
#include "hardware/pwm.h"
#include "hardware/regs/addressmap.h"
#include "hardware/regs/io_bank0.h"
#include "hardware/sync.h"
#include "hardware/timer.h"
#include "rssi.h"

namespace rx {

Counters counters;

namespace {

constexpr uint kNoDemodSM = 0xFF;
constexpr uint kCaptureEventIrqPriority = 0x40;     // GPIO + mid-message: must preempt the end of an earlier capture.
constexpr uint kCaptureCompleteIrqPriority = 0x80;  // DMA complete + short capture alarm.
constexpr uint8_t kQueueMask = cfg::kCaptureQueueDepth - 1;
static_assert((cfg::kCaptureQueueDepth & kQueueMask) == 0, "queue depth must be a power of two");

// Chip pattern for preamble chips 0 to 14, copied from ADSBee: 2 unused bits, then 2 bits per chip
// (11 = expect HI, 10 = expect LO, 0x = don't check). Pulses in chips 0, 2, 7, 9; quiet chips 4, 5, 11-14.
constexpr uint32_t kPreambleMatcherChipPattern = 0b00110011001010001100110010101010;

const uint8_t kDemodPins[kNumDemodSMs] = {PIN_DEMOD0, PIN_DEMOD1, PIN_DEMOD2, PIN_DEMOD3};

PIO matcher_pio = pio0;
PIO sampler_pio = pio1;
uint matcher_sm[kNumDemodSMs];
uint sampler_sm[kNumDemodSMs];
uint matcher_offset = 0;
uint sampler_offset = 0;
uint8_t demod_pin_to_sm[NUM_BANK0_GPIOS];
uint32_t demod_pins_mask = 0;

int sample_dma_channel[kNumDemodSMs] = {-1, -1, -1, -1};
uint32_t sample_buf[kNumDemodSMs][mode_s_soft_demod::kCaptureWords];
volatile bool capture_active[kNumDemodSMs];
volatile bool capture_is_short[kNumDemodSMs];
volatile uint32_t capture_begin_us[kNumDemodSMs];
volatile int16_t sample_rssi_mv[kNumDemodSMs];
volatile int8_t short_capture_sm = -1;
int short_capture_alarm_num = -1;

Capture queue[cfg::kCaptureQueueDepth];
volatile uint8_t queue_head = 0;  // Written by the ISR.
volatile uint8_t queue_tail = 0;  // Written by the main loop.

volatile uint32_t last_demod_begin_us = 0;

// Trigger level / noise floor state.
uint tl_pwm_slice = 0;
uint tl_pwm_chan = 0;
volatile int tl_offset_mv = cfg::kDefaultTLOffsetMV;
int tl_target_mv = 0;
int32_t noise_floor_mv = 0;
int32_t noise_floor_mv_fp = 0;
bool noise_floor_initialized = false;
uint16_t noise_floor_consecutive_outliers = 0;
uint32_t noise_floor_last_sample_ms = 0;
uint32_t noise_floor_last_accepted_ms = 0;
TLLearner tl_learner;
volatile int last_rssi_mv = 0;

bool bias_tee_on = false;
uint32_t led_off_ms = 0;
bool led_is_on = false;

inline int AdcCountsToMV(uint32_t counts) { return counts * cfg::kVDDMV / 4095; }

// ------------------------------------------------------------------------------------------------------------------
// ADC helpers
// ------------------------------------------------------------------------------------------------------------------
void __not_in_flash_func(RssiReadBegin)() {
    // A conversion started by the main loop could still be running (it is ~2us long): wait for it, bounded.
    for (uint16_t spin = 0; spin < cfg::kADCReadySpinLimit && !(adc_hw->cs & ADC_CS_READY_BITS); spin++) {
        tight_loop_contents();
    }
    adc_select_input(ADC_INPUT_RSSI);
    hw_set_bits(&adc_hw->cs, ADC_CS_START_ONCE_BITS);
}

int __not_in_flash_func(RssiReadComplete)() {
    while (!(adc_hw->cs & ADC_CS_READY_BITS)) {
    }
    return AdcCountsToMV(adc_hw->result);
}

// Blocking read from the main loop. Interrupts are off for the ~2us conversion so an ISR can never take the ADC
// away in the middle of it.
int ReadAdcBlockingMV(uint input) {
    uint32_t state = save_and_disable_interrupts();
    adc_select_input(input);
    int counts = adc_read();
    restore_interrupts(state);
    return AdcCountsToMV(counts);
}

// ------------------------------------------------------------------------------------------------------------------
// Capture control (ISR context)
// ------------------------------------------------------------------------------------------------------------------
void __not_in_flash_func(RearmSampler)(uint sm_index) {
    uint sm = sampler_sm[sm_index];
    pio_sm_set_enabled(sampler_pio, sm, false);
    dma_channel_abort(sample_dma_channel[sm_index]);
    dma_hw->ints1 = 1u << sample_dma_channel[sm_index];
    pio_sm_clear_fifos(sampler_pio, sm);
    pio_sm_restart(sampler_pio, sm);
    pio_sm_exec(sampler_pio, sm, pio_encode_jmp(sampler_offset + k_pulse_sampler_offset_idle));
    dma_channel_set_write_addr(sample_dma_channel[sm_index], sample_buf[sm_index], false);
    dma_channel_set_trans_count(sample_dma_channel[sm_index], mode_s_soft_demod::kCaptureWords, true);
    pio_sm_set_enabled(sampler_pio, sm, true);
}

void __not_in_flash_func(UpdateDebugPin)() {
#if CFG_RECOVERED_CLK_DEBUG
    bool any = false;
    for (uint i = 0; i < kNumDemodSMs; i++) any |= capture_active[i];
    gpio_put(PIN_RECOVERED_CLK, any);
#endif
}

void __not_in_flash_func(AbortCapture)(uint sm_index) {
    // The matcher is waiting after its match (or stalled on its interrupt flag): send it back to hunting. It already
    // passed the round robin token on at its edge, so the ring is unaffected.
    pio_sm_exec(matcher_pio, matcher_sm[sm_index], pio_encode_jmp(matcher_offset + k_preamble_matcher_offset_follow_irq));
    pio_interrupt_clear(matcher_pio, sm_index);
    if (short_capture_sm == static_cast<int8_t>(sm_index)) short_capture_sm = -1;
    RearmSampler(sm_index);
    capture_active[sm_index] = false;
    UpdateDebugPin();
}

void __not_in_flash_func(FinishCapture)(uint sm_index, uint16_t num_words) {
    if (short_capture_sm == static_cast<int8_t>(sm_index)) short_capture_sm = -1;
    uint8_t head = queue_head;
    uint8_t next = (head + 1) & kQueueMask;
    bool have_slot = next != queue_tail;
    if (have_slot) {
        Capture& c = queue[head];
        for (uint16_t i = 0; i < num_words; i++) c.samples[i] = sample_buf[sm_index][i];
        c.begin_us = capture_begin_us[sm_index];
        c.rssi_mv = sample_rssi_mv[sm_index];
        c.num_words = static_cast<uint8_t>(num_words);
        c.source = static_cast<uint8_t>(sm_index);
    }
    // Release the matcher (it drops its demod pin), then park the sampler for the next message.
    pio_interrupt_clear(matcher_pio, sm_index);
    hw_set_bits(&matcher_pio->inte0, 1u << (PIO_INTR_SM0_LSB + sm_index));
    RearmSampler(sm_index);
    capture_active[sm_index] = false;
    UpdateDebugPin();
    if (num_words == mode_s_soft_demod::kShortCaptureWords) counters.captures_short++; else counters.captures_long++;
    if (have_slot) {
        queue_head = next;
        uint32_t depth = (next - queue_tail) & kQueueMask;
        if (depth > counters.max_queue_depth) counters.max_queue_depth = depth;
    } else {
        counters.queue_overflows++;
    }
}

// GPIO IRQ: rising edge of a demod pin = a preamble matched.
void __not_in_flash_func(OnDemodPinChange)(uint gpio, uint32_t event_mask) {
    if (!(event_mask & GPIO_IRQ_EDGE_RISE)) return;
    uint sm_index = gpio < NUM_BANK0_GPIOS ? demod_pin_to_sm[gpio] : kNoDemodSM;
    if (sm_index == kNoDemodSM) return;
    uint32_t now_us = time_us_32();
    last_demod_begin_us = now_us;  // Lets the noise floor sampler stay away from this packet.
    if (!gpio_get(gpio)) {
        // Stale edge: this capture was already dropped or finished. The matcher is hunting again, leave it alone.
        counters.stale_edges++;
        return;
    }
    counters.preamble_matches++;
    for (uint other = 0; other < kNumDemodSMs; other++) {
        if (other == sm_index || !capture_active[other]) continue;
        uint32_t guard_us = capture_is_short[other] ? cfg::kCaptureGuardShortUs : cfg::kCaptureGuardLongUs;
        if (now_us - capture_begin_us[other] < guard_us) {
            // Matched on the data pulses of the message that capture is taking: drop it, keep the matcher hunting.
            counters.guard_drops++;
            AbortCapture(sm_index);
            return;
        }
    }
    capture_begin_us[sm_index] = now_us;
    capture_is_short[sm_index] = false;
    capture_active[sm_index] = true;
#if CFG_RECOVERED_CLK_DEBUG
    gpio_put(PIN_RECOVERED_CLK, 1);
#endif
}

// PIO0 IRQ0: a matcher is ~43us into a message. Samples RSSI, drops noise captures, spots 56 bit messages.
void __not_in_flash_func(OnDemodMid)() {
    for (uint sm_index = 0; sm_index < kNumDemodSMs; sm_index++) {
        uint32_t source_mask = 1u << (PIO_INTR_SM0_LSB + sm_index);
        if (!(matcher_pio->inte0 & source_mask) || !pio_interrupt_get(matcher_pio, sm_index)) continue;
        if (!capture_active[sm_index]) {
            // The begin interrupt for this capture was never handled. Drop it.
            counters.no_timestamp_drops++;
            AbortCapture(sm_index);
            continue;
        }
        RssiReadBegin();
        sample_rssi_mv[sm_index] = RssiReadComplete();
        // The flag stays set (it holds the matcher) until the capture is in: mask it so this ISR doesn't refire.
        hw_clear_bits(&matcher_pio->inte0, source_mask);

        // About 500 samples are in. A message keeps the comparator HI about half the time; a capture with only a
        // few HI samples means the matcher fired on noise: drop it now instead of holding the matcher and sampler.
        uint16_t hi_samples = 0;
        for (uint16_t i = 0; i < cfg::kMidCheckWords; i++) {
            uint32_t word = sample_buf[sm_index][i];
            for (uint16_t shift = 0; shift < 32; shift += 6) {
                hi_samples += mode_s_soft_demod::kPopCount6[(word >> shift) & 0x3F];
            }
        }
        if (hi_samples < cfg::kMidCheckMinHiSamples) {
            hw_set_bits(&matcher_pio->inte0, source_mask);
            counters.noise_drops++;
            AbortCapture(sm_index);
            continue;
        }
        uint32_t first_bit = mode_s_soft_demod::BitSamples(sample_buf[sm_index],
                                                           mode_s_soft_demod::kNominalStartOffsetSamples - 1);
        int first_bit_margin = mode_s_soft_demod::kPopCount6[first_bit & 0x3F] -
                               mode_s_soft_demod::kPopCount6[first_bit >> mode_s_soft_demod::kSamplesPerChip];
        // A confident 0 in the first bit of the downlink format is a 56 bit message: end its capture as soon as its
        // samples are in (one alarm at a time: if it is taken, this capture just runs its full length).
        if (first_bit_margin >= cfg::kShortCaptureMinConfidence) {
            capture_is_short[sm_index] = true;
            if (short_capture_sm < 0) {
                short_capture_sm = sm_index;
                timer_hw->alarm[short_capture_alarm_num] = timer_hw->timerawl + cfg::kShortCaptureAlarmDelayUs;
            }
        }
    }
}

void __not_in_flash_func(OnCaptureComplete)() {
    uint32_t pending = dma_hw->ints1;
    for (uint sm_index = 0; sm_index < kNumDemodSMs; sm_index++) {
        uint32_t channel_mask = 1u << sample_dma_channel[sm_index];
        if (!(pending & channel_mask)) continue;
        dma_hw->ints1 = channel_mask;
        FinishCapture(sm_index, mode_s_soft_demod::kCaptureWords);
    }
}

void __not_in_flash_func(OnShortCaptureAlarm)() {
    timer_hw->intr = 1u << short_capture_alarm_num;
    int8_t sm_index = short_capture_sm;
    short_capture_sm = -1;
    if (sm_index < 0) return;
    uint channel = sample_dma_channel[sm_index];
    uint32_t words_done = mode_s_soft_demod::kCaptureWords - dma_channel_hw_addr(channel)->transfer_count;
    if (!dma_channel_is_busy(channel) || words_done < mode_s_soft_demod::kShortCaptureWords) {
        return;  // Already finished by the DMA interrupt, or late samples: let the capture run out.
    }
    // Stop the DMA channel. Its interrupt is masked around the abort (an abort can raise it) and cleared after.
    dma_channel_set_irq1_enabled(channel, false);
    dma_channel_abort(channel);
    dma_hw->ints1 = 1u << channel;
    dma_channel_set_irq1_enabled(channel, true);
    FinishCapture(sm_index, mode_s_soft_demod::kShortCaptureWords);
}

// ------------------------------------------------------------------------------------------------------------------
// PIO setup
// ------------------------------------------------------------------------------------------------------------------
bool ClaimStateMachines() {
    for (uint i = 0; i < kNumDemodSMs; i++) {
        if (pio_sm_is_claimed(matcher_pio, i) || pio_sm_is_claimed(sampler_pio, i)) {
            Serial.printf("ERROR: PIO state machine %u is already in use by something else.\r\n", i);
            return false;
        }
    }
    for (uint i = 0; i < kNumDemodSMs; i++) {
        matcher_sm[i] = pio_claim_unused_sm(matcher_pio, true);
        sampler_sm[i] = pio_claim_unused_sm(sampler_pio, true);
    }
    return true;
}

void PIOInit() {
    const float matcher_div = (float)clock_get_hz(clk_sys) / cfg::kPreambleMatcherFreqHz;
    const float sampler_div = (float)clock_get_hz(clk_sys) / cfg::kPulseSamplerFreqHz;

    // Load the preamble matcher with the PULSES pin number patched into its two 'wait gpio' instructions.
    uint16_t matcher_code[sizeof(k_preamble_matcher_instructions) / sizeof(uint16_t)];
    memcpy(matcher_code, k_preamble_matcher_instructions, sizeof(matcher_code));
    for (uint8_t i = 0; i < k_preamble_matcher_gpio_wait_count; i++) {
        uint8_t idx = k_preamble_matcher_gpio_wait_index[i];
        matcher_code[idx] = (matcher_code[idx] & ~0x1F) | (PIN_PULSES & 0x1F);
    }
    pio_program_t matcher_prog = {};
    matcher_prog.instructions = matcher_code;
    matcher_prog.length = sizeof(matcher_code) / sizeof(uint16_t);
    matcher_prog.origin = -1;
    matcher_offset = pio_add_program(matcher_pio, &matcher_prog);

    pio_program_t sampler_prog = {};
    sampler_prog.instructions = k_pulse_sampler_instructions;
    sampler_prog.length = sizeof(k_pulse_sampler_instructions) / sizeof(uint16_t);
    sampler_prog.origin = -1;
    sampler_offset = pio_add_program(sampler_pio, &sampler_prog);

    for (uint i = 0; i < NUM_BANK0_GPIOS; i++) demod_pin_to_sm[i] = kNoDemodSM;
    demod_pins_mask = 0;
    for (uint i = 0; i < kNumDemodSMs; i++) {
        demod_pin_to_sm[kDemodPins[i]] = i;
        demod_pins_mask |= 1u << kDemodPins[i];
    }

    for (uint i = 0; i < kNumDemodSMs; i++) {
        // ---- preamble matcher ----
        uint sm = matcher_sm[i];
        pio_sm_config c = pio_get_default_sm_config();
        sm_config_set_wrap(&c, matcher_offset + k_preamble_matcher_wrap_target, matcher_offset + k_preamble_matcher_wrap);
        pio_sm_set_consecutive_pindirs(matcher_pio, sm, PIN_PULSES, 1, false);
        pio_gpio_init(matcher_pio, kDemodPins[i]);
        pio_sm_set_consecutive_pindirs(matcher_pio, sm, kDemodPins[i], 1, true);
        sm_config_set_in_pins(&c, PIN_PULSES);
        sm_config_set_jmp_pin(&c, PIN_PULSES);
        sm_config_set_set_pins(&c, kDemodPins[i], 1);
        sm_config_set_out_shift(&c, false, false, 32);  // OSR shifts left: first chip in the MSBs.
        sm_config_set_in_shift(&c, false, false, 32);
        sm_config_set_clkdiv(&c, matcher_div);
        if (i == 0) {
            // The matchers take candidate edges in turn: the first one starts right away, the others wait.
            pio_sm_exec(matcher_pio, sm, pio_encode_irq_set(true, 4));
        }
        pio_sm_init(matcher_pio, sm, matcher_offset + k_preamble_matcher_offset_follow_irq, &c);
        // Load the chip pattern into the ISR through the (otherwise unused) TX FIFO.
        pio_sm_put(matcher_pio, sm, kPreambleMatcherChipPattern);
        pio_sm_exec(matcher_pio, sm, pio_encode_pull(false, true));
        pio_sm_exec(matcher_pio, sm, pio_encode_mov(pio_isr, pio_osr));

        gpio_set_irq_enabled_with_callback(kDemodPins[i], GPIO_IRQ_EDGE_RISE, true, OnDemodPinChange);

        // ---- pulse sampler ----
        uint ssm = sampler_sm[i];
        pio_sm_config s = pio_get_default_sm_config();
        sm_config_set_wrap(&s, sampler_offset + k_pulse_sampler_wrap_target, sampler_offset + k_pulse_sampler_wrap);
        pio_sm_set_consecutive_pindirs(sampler_pio, ssm, kDemodPins[i], 1, false);
        pio_sm_set_consecutive_pindirs(sampler_pio, ssm, PIN_PULSES, 1, false);
        sm_config_set_in_pins(&s, PIN_PULSES);
        sm_config_set_jmp_pin(&s, kDemodPins[i]);
        sm_config_set_in_shift(&s, false, true, 32);  // first sample in the MSB, autopush at 32
        sm_config_set_out_shift(&s, false, false, 32);
        sm_config_set_fifo_join(&s, PIO_FIFO_JOIN_NONE);
        sm_config_set_clkdiv(&s, sampler_div);
        pio_sm_init(sampler_pio, ssm, sampler_offset + k_pulse_sampler_offset_idle, &s);

        // DMA: sampler RX FIFO -> capture buffer, one interrupt per complete capture.
        if (sample_dma_channel[i] < 0) sample_dma_channel[i] = dma_claim_unused_channel(true);
        dma_channel_config dc = dma_channel_get_default_config(sample_dma_channel[i]);
        channel_config_set_read_increment(&dc, false);
        channel_config_set_write_increment(&dc, true);
        channel_config_set_transfer_data_size(&dc, DMA_SIZE_32);
        channel_config_set_dreq(&dc, pio_get_dreq(sampler_pio, ssm, false));
        dma_channel_configure(sample_dma_channel[i], &dc, sample_buf[i], &sampler_pio->rxf[ssm],
                              mode_s_soft_demod::kCaptureWords, true);
        dma_channel_set_irq1_enabled(sample_dma_channel[i], true);
        capture_active[i] = false;
    }

    // PIO0 IRQ0: a matcher is about 43us into a message.
    for (uint i = 0; i < kNumDemodSMs; i++) {
        pio_set_irq0_source_enabled(matcher_pio, static_cast<pio_interrupt_source>(pis_interrupt0 + i), true);
    }
    irq_set_exclusive_handler(PIO0_IRQ_0, OnDemodMid);
    irq_set_priority(PIO0_IRQ_0, kCaptureEventIrqPriority);
    irq_set_enabled(PIO0_IRQ_0, true);

    // Timer alarm that ends the capture of a 56 bit message early. Driven directly (no SDK alarm pool).
    short_capture_alarm_num = hardware_alarm_claim_unused(true);
    short_capture_sm = -1;
    hw_set_bits(&timer_hw->inte, 1u << short_capture_alarm_num);
    irq_set_exclusive_handler(TIMER_IRQ_0 + short_capture_alarm_num, OnShortCaptureAlarm);
    irq_set_priority(TIMER_IRQ_0 + short_capture_alarm_num, kCaptureCompleteIrqPriority);
    irq_set_enabled(TIMER_IRQ_0 + short_capture_alarm_num, true);

    irq_set_exclusive_handler(DMA_IRQ_1, OnCaptureComplete);
    irq_set_priority(DMA_IRQ_1, kCaptureCompleteIrqPriority);
    irq_set_enabled(DMA_IRQ_1, true);

    // The message-begin interrupt shares the priority of the mid-message interrupt.
    irq_set_priority(IO_IRQ_BANK0, kCaptureEventIrqPriority);
}

void PIOEnable() {
    // Samplers first, so each is parked at idle before its matcher can raise the demod pin.
    for (uint i = 0; i < kNumDemodSMs; i++) pio_sm_set_enabled(sampler_pio, sampler_sm[i], true);
    for (uint i = 0; i < kNumDemodSMs; i++) pio_sm_set_enabled(matcher_pio, matcher_sm[i], true);
}

// ------------------------------------------------------------------------------------------------------------------
// Noise floor and trigger level (main loop)
// ------------------------------------------------------------------------------------------------------------------
void ApplyTLPwm() {
    int target = noise_floor_mv + tl_offset_mv;
    if (target < 0) target = 0;
    if (target > cfg::kVDDMV) target = cfg::kVDDMV;
    tl_target_mv = target;
    pwm_set_chan_level(tl_pwm_slice, tl_pwm_chan, target * cfg::kTLMaxPWMCount / cfg::kVDDMV);
}

void UpdateNoiseFloor() {
    // Periodically sample the RSSI line between packets and low-pass filter it to approximate the noise floor.
    uint32_t timestamp_ms = millis();
    if (timestamp_ms - noise_floor_last_sample_ms < cfg::kNoiseFloorADCSampleIntervalMs) return;
    noise_floor_last_sample_ms = timestamp_ms;

    // Refresh the PWM every pass, even when the sample below gets skipped, so a changed offset takes effect promptly.
    ApplyTLPwm();

    uint32_t demod_begin_us = last_demod_begin_us;
    // Never sample while a demodulation is in progress: the RSSI line sits at the packet's power level.
    if (gpio_get_all() & demod_pins_mask) return;
    // The RC filter takes tens of microseconds to decay after a packet, so also skip samples shortly after one began,
    // unless nothing has been accepted for a long time (a constantly busy receiver must not stall the estimate).
    bool guard_active = timestamp_ms - noise_floor_last_accepted_ms < cfg::kNoiseFloorMaxHoldMs;
    if (guard_active && time_us_32() - demod_begin_us < cfg::kNoiseFloorDemodGuardUs) return;

    int32_t sample_mv = ReadAdcBlockingMV(ADC_INPUT_RSSI);

    // Discard the sample if a demodulation began during the conversion.
    if (last_demod_begin_us != demod_begin_us) return;

    if (!noise_floor_initialized) {
        noise_floor_mv_fp = sample_mv << cfg::kNoiseFloorFixedPointShift;
        noise_floor_initialized = true;
    } else {
        int32_t delta_mv = sample_mv - noise_floor_mv;
        if (delta_mv > cfg::kNoiseFloorOutlierMV || delta_mv < -cfg::kNoiseFloorOutlierMV) {
            // Far from the floor: above it a pulse (a packet whose preamble didn't match), below it a glitch.
            // Reject, unless it has gone on so long that the floor itself must have moved (bias tee switched,
            // antenna changed): then let samples through so the estimate can follow.
            if (noise_floor_consecutive_outliers < cfg::kNoiseFloorMaxConsecutiveOutliers) {
                noise_floor_consecutive_outliers++;
                counters.noise_samples_rejected++;
                return;
            }
        } else {
            noise_floor_consecutive_outliers = 0;
        }
        noise_floor_mv_fp +=
            ((sample_mv << cfg::kNoiseFloorFixedPointShift) - noise_floor_mv_fp) / (1 << cfg::kNoiseFloorFilterShift);
    }
    noise_floor_mv = noise_floor_mv_fp >> cfg::kNoiseFloorFixedPointShift;
    noise_floor_last_accepted_ms = timestamp_ms;
    counters.noise_samples_accepted++;
}

}  // namespace

// ------------------------------------------------------------------------------------------------------------------
// Public API
// ------------------------------------------------------------------------------------------------------------------
bool Init() {
    // Trigger level PWM output.
    gpio_set_function(PIN_LEVEL_PWM, GPIO_FUNC_PWM);
    tl_pwm_slice = pwm_gpio_to_slice_num(PIN_LEVEL_PWM);
    tl_pwm_chan = pwm_gpio_to_channel(PIN_LEVEL_PWM);
    pwm_set_wrap(tl_pwm_slice, cfg::kTLMaxPWMCount);
    pwm_set_chan_level(tl_pwm_slice, tl_pwm_chan, 0);
    pwm_set_enabled(tl_pwm_slice, true);

    // ADC for the LEVEL_BIAS read-back and the RSSI line.
    adc_init();
    adc_gpio_init(PIN_LEVEL_BIAS_ADC);
    adc_gpio_init(PIN_RSSI_ADC);

    // Bias tee: active low.
    gpio_init(PIN_BIAS_TEE_EN);
    gpio_set_dir(PIN_BIAS_TEE_EN, GPIO_OUT);
    SetBiasTee(CFG_BIAS_TEE_ON_AT_BOOT);

#if CFG_RECOVERED_CLK_DEBUG
    gpio_init(PIN_RECOVERED_CLK);
    gpio_set_dir(PIN_RECOVERED_CLK, GPIO_OUT);
    gpio_put(PIN_RECOVERED_CLK, 0);
#endif
#if PIN_STATUS_LED >= 0
    pinMode(PIN_STATUS_LED, OUTPUT);
    digitalWrite(PIN_STATUS_LED, LOW);
#endif

    // Seed the noise floor with a few clean samples BEFORE the receiver starts, so the first threshold is sane.
    delay(5);
    int32_t sum = 0;
    for (int i = 0; i < 16; i++) {
        sum += ReadAdcBlockingMV(ADC_INPUT_RSSI);
        delayMicroseconds(200);
    }
    noise_floor_mv = sum / 16;
    noise_floor_mv_fp = noise_floor_mv << cfg::kNoiseFloorFixedPointShift;
    noise_floor_initialized = true;
    noise_floor_last_accepted_ms = millis();
    ApplyTLPwm();
    delay(30);  // Let the 10k / 0.1uF filter on LEVEL_BIAS (tau = 1 ms) settle before the matchers start hunting.

    if (!ClaimStateMachines()) return false;
    PIOInit();
    PIOEnable();
    return true;
}

void Update() {
    UpdateNoiseFloor();
#if PIN_STATUS_LED >= 0
    if (led_is_on && (int32_t)(millis() - led_off_ms) >= 0) {
        digitalWrite(PIN_STATUS_LED, LOW);
        led_is_on = false;
    }
#endif
}

void FlashStatusLED() {
#if PIN_STATUS_LED >= 0
    digitalWrite(PIN_STATUS_LED, HIGH);
    led_is_on = true;
    led_off_ms = millis() + 15;
#endif
}

void LoopCore1EdgeCounter() {
    // Core 1 busy-polls the latched edge flags of the PULSES pin in the GPIO block. Each flag latches in hardware, so
    // a pulse is never missed; only edges closer together than one polling iteration (~100 ns) merge into one count.
    // INTR registers hold 4 flags per GPIO (LEVEL_LOW, LEVEL_HIGH, EDGE_LOW, EDGE_HIGH), 8 GPIOs per register.
    volatile uint32_t* const intr =
        (volatile uint32_t*)(IO_BANK0_BASE + IO_BANK0_INTR0_OFFSET) + (PIN_PULSES / 8);
    const uint shift = 4 * (PIN_PULSES % 8);
    const uint32_t rise_bit = GPIO_IRQ_EDGE_RISE << shift;
    const uint32_t fall_bit = GPIO_IRQ_EDGE_FALL << shift;
    uint32_t rise = 0, fall = 0, publish = 0;
    *intr = rise_bit | fall_bit;
    while (true) {
        uint32_t v = *intr;
        uint32_t e = v & (rise_bit | fall_bit);
        if (e) {
            *intr = e;  // write-1-to-clear, touches only this pin
            rise += (e & rise_bit) != 0;
            fall += (e & fall_bit) != 0;
        }
        if (++publish >= 4096) {  // every few hundred microseconds
            publish = 0;
            counters.edges_rise = rise;
            counters.edges_fall = fall;
        }
    }
}

const Capture* PeekCapture() { return queue_tail == queue_head ? nullptr : &queue[queue_tail]; }
void PopCapture() {
    last_rssi_mv = queue[queue_tail].rssi_mv;
    queue_tail = (queue_tail + 1) & kQueueMask;
}
uint16_t CaptureQueueLength() { return (queue_head - queue_tail) & kQueueMask; }

int NoiseFloorMilliVolts() { return noise_floor_mv; }
int TLOffsetMilliVolts() { return tl_offset_mv; }
int TLTargetMilliVolts() { return tl_target_mv; }
int ReadLevelBiasMilliVolts() { return ReadAdcBlockingMV(ADC_INPUT_LEVEL_BIAS); }
int LastRssiMilliVolts() { return last_rssi_mv; }

bool SetTLOffsetMilliVolts(int offset_mv) {
    if (offset_mv > cfg::kTLOffsetMaxMV || offset_mv < cfg::kTLOffsetMinMV) return false;
    tl_offset_mv = offset_mv;
    if (tl_learner.IsActive()) tl_learner.Stop();
    ApplyTLPwm();
    return true;
}

void StartTLLearning(bool quick) {
    TLLearner::Config c;
    c.num_cycles = quick ? cfg::kTLQuickNumCycles : cfg::kTLLearningNumCycles;
    c.seconds_per_cycle = quick ? cfg::kTLQuickSecondsPerCycle : cfg::kTLLearningSecondsPerCycle;
    c.start_temperature_mv = cfg::kTLLearningStartTemperatureMV;
    c.min_offset_mv = cfg::kTLOffsetMinMV;
    c.max_offset_mv = cfg::kTLOffsetMaxMV;
    c.min_frames_per_cycle = cfg::kTLMinFramesPerCycle;
    tl_offset_mv = tl_learner.Start(tl_offset_mv, c);
}

void StopTLLearning() { tl_learner.Stop(); }

void TLLearningTick(uint32_t valid_frames_this_second) {
    if (!tl_learner.IsActive()) return;
    tl_offset_mv = tl_learner.Update(valid_frames_this_second, rp2040.hwrand32(), rp2040.hwrand32());
}

const TLLearner& Learner() { return tl_learner; }

void SetBiasTee(bool on) {
    bias_tee_on = on;
    gpio_put(PIN_BIAS_TEE_EN, on ? 0 : 1);  // P-channel MOSFET: LOW turns the bias tee on.
}
bool BiasTeeOn() { return bias_tee_on; }

int MilliVoltsTodBm(int mv) { return r1090_rssi::DetectorMilliVoltsTodBm(mv); }
int PacketdBm(int rssi_mv) { return r1090_rssi::PacketMilliVoltsTodBm(rssi_mv, noise_floor_mv); }

}  // namespace rx
