// ADS-B 1090 MHz receiver for RP2040 (arduino-pico). Front end and demodulator ported from the ADSBee project.
//
//   comparator -> PIO preamble matcher -> PIO pulse sampler -> DMA -> soft demod -> CRC -> decode
//        -> USB serial (human readable debug)   and   UART1 binary protocol to the host system
//   AD8313 RSSI -> noise floor tracker -> trigger level PWM  (+ simulated annealing "auto threshold")
//
// Nothing in the loop blocks on a serial port: both outputs go through byte rings that are drained only as fast as
// the port accepts data (see tx_ring.h); if a reader is slow or absent, output is dropped, never the decoding.
#include <Arduino.h>
#include <stdarg.h>

#include "app.h"
#include "config.h"
#include "fmt.h"
#include "hardware/clocks.h"
#include "mode_s_decoder.h"
#include "mode_s_soft_demod.h"
#include "protocol.h"
#include "receiver.h"
#include "tx_ring.h"

mode_s::Decoder g_decoder;
DecodeStats g_ds;
RuntimeConfig g_cfg;

namespace {

uint8_t usb_storage[USB_TX_RING_BYTES];
TxRing usb_ring(usb_storage, sizeof usb_storage);
uint32_t usb_dropped = 0;

DecodeStats ds_prev;
rx::Counters rc_prev;
uint32_t last_stats_ms = 0;
uint32_t valid_at_last_tick = 0;
uint32_t boot_ms = 0;
bool learning_was_active = false;
uint32_t overflow_seen = 0;

uint64_t ExtendTimestamp(uint32_t begin_us) {
    uint64_t now = time_us_64();
    uint64_t ts = (now & ~0xFFFFFFFFull) | begin_us;
    if (ts > now) ts -= 0x100000000ull;
    return ts;
}

const char* Stamp() {
    static char b[16];
    uint32_t ms = millis() - boot_ms;
    snprintf(b, sizeof b, "%lu.%03lu", (unsigned long)(ms / 1000), (unsigned long)(ms % 1000));
    return b;
}

void HandleCapture(const rx::Capture& cap) {
    mode_s_soft_demod::Result result;
    bool retry = rx::CaptureQueueLength() < cfg::kMaxBacklogForOffsetRetry;
    g_ds.demod_calls++;
    if (!mode_s_soft_demod::Demodulate(cap.samples, cap.num_words, result, retry) || result.len_bits == 0) {
        g_ds.demod_none++;
        return;
    }
    int rssi_dbm = rx::PacketdBm(cap.rssi_mv);
    mode_s::Frame f = g_decoder.Ingest(result, (int16_t)rssi_dbm, millis());
    if (f.len_bytes == 0) return;
    if (f.len_bytes == 7) g_ds.short_msgs++; else g_ds.long_msgs++;
    uint64_t ts = ExtendTimestamp(cap.begin_us);

    char text[220];
    char hex[2 * 14 + 1];
    for (int i = 0; i < f.len_bytes; i++) snprintf(hex + 2 * i, 3, "%02X", f.bytes[i]);

    switch (f.verdict) {
        case mode_s::Verdict::kValid:
            g_ds.valid++;
            if (f.counts_as_squitter) g_ds.valid_squitter++;
            else if (f.counts_as_extended) g_ds.valid_extended++;
            else g_ds.valid_ap++;
            if (f.flipped_bits == 1) g_ds.fixed1++;
            if (f.flipped_bits == 2) g_ds.fixed2++;
            if (f.from_retry) g_ds.retry_rescues++;
            rx::FlashStatusLED();
            proto::SendFrame(f, ts, cap.rssi_mv);  // to the host first: lowest latency
            if (g_cfg.usb_print_frames) {
                g_decoder.Describe(f, text, sizeof text);
                if (g_cfg.usb_raw_hex) UsbPrintf("[%s] *%s; %s\r\n", Stamp(), hex, text);
                else UsbPrintf("[%s] %s\r\n", Stamp(), text);
            }
            break;
        case mode_s::Verdict::kBadCRC:
            g_ds.bad_crc++;
            proto::SendBadFrame(f, ts, cap.rssi_mv);
            if (g_cfg.usb_print_bad) UsbPrintf("[%s] BAD CRC DF%u *%s; rssi=%ddBm\r\n", Stamp(), f.df, hex, rssi_dbm);
            break;
        case mode_s::Verdict::kUnknownAddress:
            g_ds.unknown_addr++;
            proto::SendBadFrame(f, ts, cap.rssi_mv);
            if (g_cfg.usb_print_bad) UsbPrintf("[%s] unverified DF%u addr=%06lX *%s;\r\n", Stamp(), f.df, (unsigned long)f.icao, hex);
            break;
        default:
            g_ds.ignored++;
            break;
    }
}

void PrintAircraft() {
    UsbPrintf("---- aircraft table: %d tracked, %d with position ----\r\n", g_decoder.NumAircraft(), g_decoder.NumWithPosition());
    uint32_t now = millis();
    for (int i = 0; i < cfg::kMaxAircraft; i++) {
        const mode_s::Aircraft& a = g_decoder.Table()[i];
        if (!a.icao) continue;
        char line[200];
        int n = snprintf(line, sizeof line, "%06lX %-8s ", (unsigned long)a.icao, a.callsign);
        if (a.has_altitude) n += snprintf(line + n, sizeof line - n, "%6dft ", (int)a.altitude_ft);
        if (a.has_position) n += snprintf(line + n, sizeof line - n, "%s %s ", fx(a.lat, 5), fx(a.lon, 5));
        if (a.has_velocity) n += snprintf(line + n, sizeof line - n, "%skt %sdeg%s %+dfpm ", fx(a.speed_kt, 0), fx(a.heading_deg, 1), a.speed_is_airspeed ? "(IAS)" : "", a.vrate_fpm);
        if (a.has_squawk) n += snprintf(line + n, sizeof line - n, "sq%04u ", a.squawk);
        if (a.emergency) n += snprintf(line + n, sizeof line - n, "EMERGENCY%u ", a.emergency);
        snprintf(line + n, sizeof line - n, "msgs=%lu rssi=%ddBm age=%ss\r\n", (unsigned long)a.messages, a.last_rssi_dbm, fx((now - a.last_seen_ms) / 1000.0, 1));
        UsbPrint(line);
    }
}

void PrintHelp() {
    UsbPrint(
        "\r\nCommands (single key):\r\n"
        "  h  help                         a  aircraft table\r\n"
        "  f  toggle valid frame printing  b  toggle printing of bad-CRC / unverified frames\r\n"
        "  w  toggle raw hex in frame line s  toggle the 1 s statistics block\r\n"
        "  l  start threshold learning (20 min)   q  quick learning (4 min)   x  stop learning\r\n"
        "  + / -  threshold offset +-10 mV (stops learning)   0 reset offset to default\r\n"
        "  t  toggle bias tee (external antenna power)\r\n\r\n");
}

void HandleKey(int c) {
    switch (c) {
        case 'h': case '?': PrintHelp(); break;
        case 'a': PrintAircraft(); break;
        case 'f': g_cfg.usb_print_frames = !g_cfg.usb_print_frames; UsbPrintf("frame printing %s\r\n", g_cfg.usb_print_frames ? "on" : "off"); break;
        case 'b': g_cfg.usb_print_bad = !g_cfg.usb_print_bad; UsbPrintf("bad frame printing %s\r\n", g_cfg.usb_print_bad ? "on" : "off"); break;
        case 'w': g_cfg.usb_raw_hex = !g_cfg.usb_raw_hex; break;
        case 's': g_cfg.usb_print_stats = !g_cfg.usb_print_stats; UsbPrintf("stats %s\r\n", g_cfg.usb_print_stats ? "on" : "off"); break;
        case 'l': rx::StartTLLearning(false); proto::SendEvent(proto::kEvLearnStart, 1); UsbPrintf("Threshold learning started: %u cycles x %us.\r\n", cfg::kTLLearningNumCycles, cfg::kTLLearningSecondsPerCycle); break;
        case 'q': rx::StartTLLearning(true); proto::SendEvent(proto::kEvLearnStart, 2); UsbPrintf("Quick threshold learning started: %u cycles x %us.\r\n", cfg::kTLQuickNumCycles, cfg::kTLQuickSecondsPerCycle); break;
        case 'x': rx::StopTLLearning(); UsbPrintf("Learning stopped, offset stays %d mV.\r\n", rx::TLOffsetMilliVolts()); break;
        case '+': rx::SetTLOffsetMilliVolts(rx::TLOffsetMilliVolts() + 10); UsbPrintf("offset = %d mV\r\n", rx::TLOffsetMilliVolts()); break;
        case '-': rx::SetTLOffsetMilliVolts(rx::TLOffsetMilliVolts() - 10); UsbPrintf("offset = %d mV\r\n", rx::TLOffsetMilliVolts()); break;
        case '0': rx::SetTLOffsetMilliVolts(cfg::kDefaultTLOffsetMV); UsbPrintf("offset = %d mV\r\n", rx::TLOffsetMilliVolts()); break;
        case 't': rx::SetBiasTee(!rx::BiasTeeOn()); UsbPrintf("bias tee %s\r\n", rx::BiasTeeOn() ? "ON" : "off"); break;
        default: break;
    }
}

void PrintStats(uint32_t dt_ms) {
    const rx::Counters& c = rx::counters;
    double k = 1000.0 / dt_ms;
    auto r = [&](uint32_t now, uint32_t prev) { return fx((now - prev) * k, 1); };

    int noise = rx::NoiseFloorMilliVolts();
    int level_meas = rx::ReadLevelBiasMilliVolts();
    // LEVEL_BIAS is loaded by the 100k into the comparator input: measured = noise + 11/12 of the offset, and the
    // comparator input ends up offset/12 above the average detector voltage.
    int eff_margin = (level_meas - noise) / 11;
    const TLLearner& L = rx::Learner();

    UsbPrintf("\r\n==== t=%lus ==========================================================\r\n", (unsigned long)((millis() - boot_ms) / 1000));
    UsbPrintf("PREAMBLE  detected %s/s | dropped: guard %s/s, noise %s/s, stale %s/s | captures long %s/s short %s/s | queue drops %lu (max depth %lu)\r\n",
              r(c.preamble_matches, rc_prev.preamble_matches), r(c.guard_drops, rc_prev.guard_drops),
              r(c.noise_drops, rc_prev.noise_drops), r(c.stale_edges, rc_prev.stale_edges),
              r(c.captures_long, rc_prev.captures_long), r(c.captures_short, rc_prev.captures_short),
              (unsigned long)c.queue_overflows, (unsigned long)c.max_queue_depth);
    UsbPrintf("DECODE    valid %s/s (DF11 %s, DF17/18 %s, addr-parity %s) | bad CRC %s/s | unverified %s/s | no message %s/s | fixed 1b %lu 2b %lu retry %lu (totals)\r\n",
              r(g_ds.valid, ds_prev.valid), r(g_ds.valid_squitter, ds_prev.valid_squitter),
              r(g_ds.valid_extended, ds_prev.valid_extended), r(g_ds.valid_ap, ds_prev.valid_ap),
              r(g_ds.bad_crc, ds_prev.bad_crc), r(g_ds.unknown_addr, ds_prev.unknown_addr),
              r(g_ds.demod_none + g_ds.ignored, ds_prev.demod_none + ds_prev.ignored),
              (unsigned long)g_ds.fixed1, (unsigned long)g_ds.fixed2, (unsigned long)g_ds.retry_rescues);
    UsbPrintf("THRESHOLD noise floor %d mV (~%d dBm*) | offset %d mV | auto target (PWM) %d mV | measured LEVEL_BIAS %d mV | effective margin over noise ~%d mV (~%s dB)\r\n",
              noise, rx::MilliVoltsTodBm(noise), rx::TLOffsetMilliVolts(), rx::TLTargetMilliVolts(), level_meas, eff_margin, fx(eff_margin / 17.6, 1));
    UsbPrintf("SIGNAL    last packet RSSI %d mV (~%d dBm*) | noise-floor samples ok %s/s rejected %s/s\r\n",
              rx::LastRssiMilliVolts(), rx::PacketdBm(rx::LastRssiMilliVolts()),
              r(c.noise_samples_accepted, rc_prev.noise_samples_accepted), r(c.noise_samples_rejected, rc_prev.noise_samples_rejected));
#if CFG_EDGE_COUNTER_ON_CORE1
    UsbPrintf("PULSES    comparator transitions: rising %s/s, falling %s/s\r\n", r(c.edges_rise, rc_prev.edges_rise), r(c.edges_fall, rc_prev.edges_fall));
#endif
    if (L.IsActive()) {
        UsbPrintf("LEARNING  cycle %u/%u, second %u | temperature %u mV | accepted offset %d mV, candidate %d mV (%s in use now) | last cycle: accepted %lu frames vs candidate %lu -> %s\r\n",
                  L.GetCycle() + 1, L.GetNumCycles(), L.GetSecondInCycle(), L.GetTemperatureMV(), L.GetAcceptedOffsetMV(),
                  L.GetCandidateOffsetMV(), L.CandidateInUse() ? "candidate" : "accepted",
                  (unsigned long)L.GetLastAcceptedFrames(), (unsigned long)L.GetLastCandidateFrames(),
                  L.GetLastWasAccepted() ? "candidate taken" : "kept");
    } else {
        UsbPrintf("LEARNING  idle (offset fixed at %d mV). 'l' starts a full run, 'q' a quick one.\r\n", rx::TLOffsetMilliVolts());
    }
    UsbPrintf("TRAFFIC   %d aircraft tracked, %d with position | messages 56-bit %lu, 112-bit %lu | valid total %lu\r\n",
              g_decoder.NumAircraft(), g_decoder.NumWithPosition(), (unsigned long)g_ds.short_msgs, (unsigned long)g_ds.long_msgs, (unsigned long)g_ds.valid);
    UsbPrintf("OUTPUT    host UART dropped %lu packets | USB console dropped %lu lines\r\n", (unsigned long)proto::TxDropped(), (unsigned long)usb_dropped);
    UsbPrint("          (* dBm uses the ADSBee detector calibration, not calibrated for your LNA chain)\r\n");
}

void PumpUsb() {
    if (!Serial) { usb_ring.Clear(); return; }  // nobody is listening: don't let old text pile up
    usb_ring.Pump(Serial);
}

}  // namespace

void UsbPrint(const char* s) {
    if (!Serial) return;
    if (!usb_ring.Enqueue((const uint8_t*)s, strlen(s))) usb_dropped++;
}

void UsbPrintf(const char* fmt, ...) {
    if (!Serial) return;
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (n < 0) return;
    if (n >= (int)sizeof buf) n = sizeof buf - 1;
    if (!usb_ring.Enqueue((const uint8_t*)buf, n)) usb_dropped++;
}

void setup() {
    Serial.begin(115200);
    uint32_t t0 = millis();
    while (!Serial && millis() - t0 < 2000) delay(10);  // brief wait so the banner is seen; the receiver starts regardless
    boot_ms = millis();
    UsbPrint("\r\nADS-B 1090 receiver (ADSBee front end port) booting\r\n");
    UsbPrintf("sys clock %lu MHz | PULSES=GPIO%d LEVEL_PWM=GPIO%d LEVEL_BIAS=GPIO%d RSSI=GPIO%d demod pins %d,%d,%d,%d | host UART TX=GPIO%d RX=GPIO%d %d baud\r\n",
              (unsigned long)(clock_get_hz(clk_sys) / 1000000), PIN_PULSES, PIN_LEVEL_PWM, PIN_LEVEL_BIAS_ADC, PIN_RSSI_ADC,
              PIN_DEMOD0, PIN_DEMOD1, PIN_DEMOD2, PIN_DEMOD3, HOST_UART_TX_PIN, HOST_UART_RX_PIN, HOST_UART_BAUD);
    if (clock_get_hz(clk_sys) % cfg::kPreambleMatcherFreqHz != 0)
        UsbPrint("WARNING: sys clock is not a multiple of 48 MHz, PIO divider is fractional (set board_build.f_cpu = 144000000L).\r\n");
    PumpUsb();

    proto::Init();
    if (!rx::Init()) {
        UsbPrint("FATAL: receiver init failed.\r\n");
        PumpUsb();
        while (true) { delay(100); PumpUsb(); }
    }
    UsbPrintf("receiver running. initial noise floor %d mV, threshold offset %d mV. Press 'h' for commands.\r\n",
              rx::NoiseFloorMilliVolts(), rx::TLOffsetMilliVolts());
#if CFG_LEARN_THRESHOLD_AT_BOOT
    rx::StartTLLearning(false);
    UsbPrint("Automatic threshold learning started (needs aircraft traffic; ~20 min).\r\n");
#endif
    learning_was_active = rx::Learner().IsActive();
    proto::SendEvent(proto::kEvBoot, 0);
    if (learning_was_active) proto::SendEvent(proto::kEvLearnStart, 1);
    last_stats_ms = millis();
}

void loop() {
    rx::Update();

    // Demodulate everything the ISRs queued. Serial output is only queued, never waited for.
    while (const rx::Capture* cap = rx::PeekCapture()) {
        HandleCapture(*cap);
        rx::PopCapture();
        rx::Update();
        proto::Poll();
    }

    proto::Poll();
    while (Serial.available()) HandleKey(Serial.read());

    uint32_t now = millis();
    if (now - last_stats_ms >= CFG_STATS_PERIOD_MS) {
        uint32_t dt = now - last_stats_ms;
        last_stats_ms = now;
        // Threshold learning is scored on valid frames per second.
        rx::TLLearningTick(g_ds.valid - valid_at_last_tick);
        valid_at_last_tick = g_ds.valid;
        bool active = rx::Learner().IsActive();
        if (learning_was_active && !active) proto::SendEvent(proto::kEvLearnDone, rx::TLOffsetMilliVolts());
        if (learning_was_active && !active) UsbPrintf("Threshold learning finished: offset %d mV. Put this in kDefaultTLOffsetMV to keep it.\r\n", rx::TLOffsetMilliVolts());
        learning_was_active = active;
        if (rx::counters.queue_overflows != overflow_seen) {
            overflow_seen = rx::counters.queue_overflows;
            proto::SendEvent(proto::kEvCaptureOverflow, overflow_seen);
        }
        g_decoder.Prune(now);
        if (g_cfg.usb_print_stats) PrintStats(dt);
        ds_prev = g_ds;
        rc_prev.preamble_matches = rx::counters.preamble_matches;
        rc_prev.guard_drops = rx::counters.guard_drops;
        rc_prev.noise_drops = rx::counters.noise_drops;
        rc_prev.stale_edges = rx::counters.stale_edges;
        rc_prev.captures_long = rx::counters.captures_long;
        rc_prev.captures_short = rx::counters.captures_short;
        rc_prev.edges_rise = rx::counters.edges_rise;
        rc_prev.edges_fall = rx::counters.edges_fall;
        rc_prev.noise_samples_accepted = rx::counters.noise_samples_accepted;
        rc_prev.noise_samples_rejected = rx::counters.noise_samples_rejected;
    }
    PumpUsb();
}

void setup1() {}

void loop1() {
#if CFG_EDGE_COUNTER_ON_CORE1
    rx::LoopCore1EdgeCounter();  // never returns
#else
    delay(1000);
#endif
}
