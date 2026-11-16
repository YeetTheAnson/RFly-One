#include "protocol.h"

#include <Arduino.h>
#include <string.h>

#include "app.h"
#include "hardware/clocks.h"
#include "receiver.h"
#include "tx_ring.h"

namespace proto {
namespace {

constexpr uint8_t kFwMajor = 1, kFwMinor = 1, kFwPatch = 0;
constexpr size_t kMaxRaw = 300;  // type + seq + payload + crc16, before COBS

uint8_t tx_storage[HOST_TX_RING_BYTES];
TxRing tx_ring(tx_storage, sizeof tx_storage);

uint8_t rx_buf[kMaxRaw + 8];
size_t rx_len = 0;
bool rx_overflow = false;

uint8_t frame_seq = 0, status_seq = 0, misc_seq = 0;
uint32_t last_status_ms = 0, last_aircraft_ms = 0;

struct Stats {
    uint32_t frames_sent = 0, frames_dropped = 0, other_dropped = 0, rx_bad = 0, rx_cmds = 0;
} st;

// ---- CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) ----
uint16_t Crc16(const uint8_t* d, size_t n) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < n; i++) {
        crc ^= (uint16_t)d[i] << 8;
        for (int b = 0; b < 8; b++) crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
    }
    return crc;
}

// ---- COBS ----
size_t CobsEncode(const uint8_t* in, size_t n, uint8_t* out) {
    size_t read = 0, write = 1, code_idx = 0;
    uint8_t code = 1;
    while (read < n) {
        if (in[read] == 0) {
            out[code_idx] = code; code = 1; code_idx = write++; read++;
        } else {
            out[write++] = in[read++]; code++;
            if (code == 0xFF) { out[code_idx] = code; code = 1; code_idx = write++; }
        }
    }
    out[code_idx] = code;
    return write;
}

size_t CobsDecode(const uint8_t* in, size_t n, uint8_t* out) {
    size_t r = 0, w = 0;
    while (r < n) {
        uint8_t code = in[r++];
        if (code == 0) return 0;
        for (uint8_t i = 1; i < code; i++) {
            if (r >= n) return 0;
            out[w++] = in[r++];
        }
        if (code != 0xFF && r < n) out[w++] = 0;
    }
    return w;
}

// ---- little endian payload writer ----
struct Writer {
    uint8_t buf[260];
    size_t n = 0;
    void U8(uint32_t v) { buf[n++] = v; }
    void U16(uint32_t v) { U8(v); U8(v >> 8); }
    void U24(uint32_t v) { U8(v); U8(v >> 8); U8(v >> 16); }
    void U32(uint32_t v) { U16(v); U16(v >> 16); }
    void U64(uint64_t v) { U32((uint32_t)v); U32((uint32_t)(v >> 32)); }
    void Bytes(const void* p, size_t len) { memcpy(buf + n, p, len); n += len; }
};

// Builds one framed packet and queues it atomically (no interleaving possible: whole packet or nothing).
// low_priority packets leave HOST_TX_LOW_PRIORITY_RESERVE bytes free for frames and command replies.
bool Send(uint8_t type, uint8_t seq, const uint8_t* payload, size_t len, bool low_priority) {
    if (len + 4 > kMaxRaw) return false;
    uint8_t raw[kMaxRaw];
    raw[0] = type;
    raw[1] = seq;
    memcpy(raw + 2, payload, len);
    uint16_t crc = Crc16(raw, 2 + len);
    raw[2 + len] = crc & 0xFF;
    raw[3 + len] = crc >> 8;
    uint8_t enc[kMaxRaw + 4];
    size_t n = CobsEncode(raw, 4 + len, enc);
    enc[n++] = 0x00;  // delimiter
    uint32_t need = n + (low_priority ? HOST_TX_LOW_PRIORITY_RESERVE : 0);
    if (tx_ring.Free() < need) return false;
    return tx_ring.Enqueue(enc, n);
}

void SendAck(uint8_t req_type, uint8_t req_seq, uint8_t status, const uint8_t* data = nullptr, size_t len = 0) {
    uint8_t p[40];
    p[0] = req_type;
    p[1] = status;
    if (len > sizeof(p) - 2) len = sizeof(p) - 2;
    if (len) memcpy(p + 2, data, len);
    if (!Send(kAck, req_seq, p, 2 + len, false)) st.other_dropped++;
}

// ---- STATUS ----
struct __attribute__((packed)) StatusPayload {
    uint32_t uptime_ms;
    uint16_t interval_ms;
    uint32_t preamble_matches, guard_drops, noise_drops, stale_edges, captures_long, captures_short, capture_overflows;
    uint8_t capture_queue_depth, capture_queue_max_depth;
    uint32_t edges_rise, edges_fall;
    uint32_t demod_calls, demod_none, valid, valid_df11, valid_df17_18, valid_addr_parity, bad_crc, unverified, ignored;
    uint32_t fixed_1bit, fixed_2bit, retry_rescues;
    uint16_t noise_floor_mv, last_rssi_mv, tl_offset_mv, tl_target_mv, level_bias_mv;
    uint8_t learning_active, learning_candidate_in_use;
    uint16_t learn_cycle, learn_cycles, learn_temp_mv, learn_accepted_mv, learn_candidate_mv;
    uint8_t aircraft, aircraft_with_position, bias_tee, reserved;
    uint32_t tx_frames_sent, tx_frames_dropped, tx_other_dropped, rx_bad_packets, rx_commands;
    uint16_t tx_ring_high_water, tx_ring_used;
};

void SendStatus(uint8_t seq, bool low_priority) {
    StatusPayload s;
    memset(&s, 0, sizeof s);
    const rx::Counters& c = rx::counters;
    const TLLearner& L = rx::Learner();
    s.uptime_ms = millis();
    s.interval_ms = g_cfg.status_interval_ms > 65535 ? 65535 : g_cfg.status_interval_ms;
    s.preamble_matches = c.preamble_matches; s.guard_drops = c.guard_drops; s.noise_drops = c.noise_drops;
    s.stale_edges = c.stale_edges; s.captures_long = c.captures_long; s.captures_short = c.captures_short;
    s.capture_overflows = c.queue_overflows;
    s.capture_queue_depth = rx::CaptureQueueLength(); s.capture_queue_max_depth = c.max_queue_depth;
    s.edges_rise = c.edges_rise; s.edges_fall = c.edges_fall;
    s.demod_calls = g_ds.demod_calls; s.demod_none = g_ds.demod_none; s.valid = g_ds.valid;
    s.valid_df11 = g_ds.valid_squitter; s.valid_df17_18 = g_ds.valid_extended; s.valid_addr_parity = g_ds.valid_ap;
    s.bad_crc = g_ds.bad_crc; s.unverified = g_ds.unknown_addr; s.ignored = g_ds.ignored;
    s.fixed_1bit = g_ds.fixed1; s.fixed_2bit = g_ds.fixed2; s.retry_rescues = g_ds.retry_rescues;
    s.noise_floor_mv = rx::NoiseFloorMilliVolts(); s.last_rssi_mv = rx::LastRssiMilliVolts();
    s.tl_offset_mv = rx::TLOffsetMilliVolts(); s.tl_target_mv = rx::TLTargetMilliVolts();
    s.level_bias_mv = rx::ReadLevelBiasMilliVolts();
    s.learning_active = L.IsActive(); s.learning_candidate_in_use = L.CandidateInUse();
    s.learn_cycle = L.GetCycle(); s.learn_cycles = L.GetNumCycles(); s.learn_temp_mv = L.GetTemperatureMV();
    s.learn_accepted_mv = L.GetAcceptedOffsetMV(); s.learn_candidate_mv = L.GetCandidateOffsetMV();
    s.aircraft = g_decoder.NumAircraft(); s.aircraft_with_position = g_decoder.NumWithPosition();
    s.bias_tee = rx::BiasTeeOn();
    s.tx_frames_sent = st.frames_sent; s.tx_frames_dropped = st.frames_dropped; s.tx_other_dropped = st.other_dropped;
    s.rx_bad_packets = st.rx_bad; s.rx_commands = st.rx_cmds;
    s.tx_ring_high_water = tx_ring.high_water; s.tx_ring_used = tx_ring.Used();
    if (!Send(kStatus, seq, (const uint8_t*)&s, sizeof s, low_priority)) st.other_dropped++;
}

// ---- AIRCRAFT list ----
int SendAircraftList(uint8_t seq, bool low_priority) {
    int total = g_decoder.NumAircraft();
    int index = 0;
    uint32_t now = millis();
    for (int i = 0; i < cfg::kMaxAircraft; i++) {
        const mode_s::Aircraft& a = g_decoder.Table()[i];
        if (!a.icao) continue;
        Writer w;
        w.U8(index++); w.U8(total);
        w.U24(a.icao);
        char cs[8] = {0};
        memcpy(cs, a.callsign, 8);
        w.Bytes(cs, 8);
        w.U8((a.has_altitude ? 1 : 0) | (a.has_position ? 2 : 0) | (a.has_velocity ? 4 : 0) | (a.has_squawk ? 8 : 0) |
             (a.speed_is_airspeed ? 16 : 0));
        w.U32((uint32_t)a.altitude_ft);
        w.U32((uint32_t)(int32_t)(a.lat * 1e7)); w.U32((uint32_t)(int32_t)(a.lon * 1e7));
        w.U16((uint16_t)(a.speed_kt * 10)); w.U16((uint16_t)(a.heading_deg * 100));
        w.U16((uint16_t)(int16_t)a.vrate_fpm);
        w.U16(a.squawk); w.U8(a.emergency);
        w.U32(now - a.last_seen_ms); w.U32(a.messages); w.U16((uint16_t)a.last_rssi_dbm);
        if (!Send(kAircraft, seq, w.buf, w.n, low_priority)) st.other_dropped++;
    }
    return total;
}

// ---- config keys ----
enum ConfigKey : uint8_t {
    kKeyStatusInterval = 1, kKeyFramesEnabled = 2, kKeyBadFramesEnabled = 3, kKeyAircraftInterval = 4, kKeyDfMask = 5,
    kKeyTlOffsetMv = 6, kKeyLearning = 7, kKeyBiasTee = 8, kKeyUsbFrames = 9, kKeyUsbStats = 10,
};
enum AckStatus : uint8_t { kOk = 0, kUnknownCmd = 1, kBadLength = 2, kBadValue = 3 };

bool GetConfig(uint8_t key, uint32_t& v) {
    switch (key) {
        case kKeyStatusInterval: v = g_cfg.status_interval_ms; return true;
        case kKeyFramesEnabled: v = g_cfg.frames_enabled; return true;
        case kKeyBadFramesEnabled: v = g_cfg.bad_frames_enabled; return true;
        case kKeyAircraftInterval: v = g_cfg.aircraft_interval_ms; return true;
        case kKeyDfMask: v = g_cfg.df_mask; return true;
        case kKeyTlOffsetMv: v = rx::TLOffsetMilliVolts(); return true;
        case kKeyLearning: v = rx::Learner().IsActive(); return true;
        case kKeyBiasTee: v = rx::BiasTeeOn(); return true;
        case kKeyUsbFrames: v = g_cfg.usb_print_frames; return true;
        case kKeyUsbStats: v = g_cfg.usb_print_stats; return true;
        default: return false;
    }
}

uint8_t SetConfig(uint8_t key, uint32_t v) {
    switch (key) {
        case kKeyStatusInterval:
            if (v != 0 && v < 50) return kBadValue;
            g_cfg.status_interval_ms = v; last_status_ms = millis(); return kOk;
        case kKeyFramesEnabled: g_cfg.frames_enabled = v != 0; return kOk;
        case kKeyBadFramesEnabled: g_cfg.bad_frames_enabled = v != 0; return kOk;
        case kKeyAircraftInterval:
            if (v != 0 && v < 100) return kBadValue;
            g_cfg.aircraft_interval_ms = v; last_aircraft_ms = millis(); return kOk;
        case kKeyDfMask: g_cfg.df_mask = v; return kOk;
        case kKeyTlOffsetMv: return rx::SetTLOffsetMilliVolts((int)v) ? kOk : kBadValue;  // also stops learning
        case kKeyLearning:
            if (v == 0) rx::StopTLLearning();
            else if (v == 1 || v == 2) { rx::StartTLLearning(v == 2); SendEvent(kEvLearnStart, v); }
            else return kBadValue;
            return kOk;
        case kKeyBiasTee: rx::SetBiasTee(v != 0); return kOk;
        case kKeyUsbFrames: g_cfg.usb_print_frames = v != 0; return kOk;
        case kKeyUsbStats: g_cfg.usb_print_stats = v != 0; return kOk;
        default: return kUnknownCmd;
    }
}

void SendInfo(uint8_t seq) {
    Writer w;
    w.U8(kProtocolVersion); w.U8(kFwMajor); w.U8(kFwMinor); w.U8(kFwPatch);
    w.U16(clock_get_hz(clk_sys) / 1000000);
    w.U32(HOST_UART_BAUD);
    w.U8(cfg::kMaxAircraft);
    w.U32(millis());
    if (!Send(kInfo, seq, w.buf, w.n, false)) st.other_dropped++;
}

void HandlePacket(const uint8_t* raw, size_t n) {
    // raw = type, seq, payload..., crc16
    if (n < 4 || Crc16(raw, n - 2) != (uint16_t)(raw[n - 2] | (raw[n - 1] << 8))) { st.rx_bad++; return; }
    uint8_t type = raw[0], seq = raw[1];
    const uint8_t* p = raw + 2;
    size_t len = n - 4;
    st.rx_cmds++;
    switch (type) {
        case kCmdPing: { uint32_t t = millis(); SendAck(type, seq, kOk, (uint8_t*)&t, 4); break; }
        case kCmdGetInfo: SendInfo(seq); break;
        case kCmdGetStatus: SendStatus(seq, false); break;
        case kCmdGetAircraft: {
            uint8_t count = (uint8_t)SendAircraftList(seq, false);
            SendAck(type, seq, kOk, &count, 1);  // terminator: data = number of AIRCRAFT packets sent
            break;
        }
        case kCmdSetConfig: {
            if (len != 5) { SendAck(type, seq, kBadLength); break; }
            uint32_t v = p[1] | (p[2] << 8) | (p[3] << 16) | ((uint32_t)p[4] << 24);
            SendAck(type, seq, SetConfig(p[0], v), p, 1);  // echoes the key
            break;
        }
        case kCmdGetConfig: {
            uint32_t v;
            if (len != 1) { SendAck(type, seq, kBadLength); break; }
            if (!GetConfig(p[0], v)) { SendAck(type, seq, kBadValue); break; }
            uint8_t d[5] = {p[0], (uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v >> 16), (uint8_t)(v >> 24)};
            SendAck(type, seq, kOk, d, 5);
            break;
        }
        case kCmdClearAircraft: g_decoder = mode_s::Decoder(); SendAck(type, seq, kOk); break;
        case kCmdReboot: SendAck(type, seq, kOk); tx_ring.Pump(Serial2); delay(20); rp2040.reboot(); break;
        case kCmdBootloader: SendAck(type, seq, kOk); tx_ring.Pump(Serial2); delay(20); rp2040.rebootToBootloader(); break;
        default: SendAck(type, seq, kUnknownCmd); break;
    }
}

void PollRx() {
    // Non-blocking: only handles what is already in the UART software FIFO.
    int budget = 512;
    while (budget-- > 0 && Serial2.available() > 0) {
        int c = Serial2.read();
        if (c < 0) break;
        if (c == 0) {
            if (!rx_overflow && rx_len > 0) {
                uint8_t dec[kMaxRaw + 8];
                size_t n = CobsDecode(rx_buf, rx_len, dec);
                if (n) HandlePacket(dec, n); else st.rx_bad++;
            }
            rx_len = 0;
            rx_overflow = false;
        } else if (rx_len < kMaxRaw + 4) {
            rx_buf[rx_len++] = (uint8_t)c;
        } else {
            rx_overflow = true;
        }
    }
}

}  // namespace

void Init() {
    Serial2.setTX(HOST_UART_TX_PIN);
    Serial2.setRX(HOST_UART_RX_PIN);
    Serial2.setFIFOSize(1024);
    Serial2.begin(HOST_UART_BAUD);
    last_status_ms = millis();
    last_aircraft_ms = last_status_ms;
}

void Poll() {
    tx_ring.Pump(Serial2);
    PollRx();
    uint32_t now = millis();
    if (g_cfg.status_interval_ms && now - last_status_ms >= g_cfg.status_interval_ms) {
        last_status_ms = now;
        SendStatus(status_seq++, true);
    }
    if (g_cfg.aircraft_interval_ms && now - last_aircraft_ms >= g_cfg.aircraft_interval_ms) {
        last_aircraft_ms = now;
        SendAircraftList(misc_seq++, true);
    }
    tx_ring.Pump(Serial2);
}

void SendFrame(const mode_s::Frame& f, uint64_t ts_us, uint16_t rssi_mv) {
    if (!g_cfg.frames_enabled || !(g_cfg.df_mask & (1u << (f.df & 31)))) return;
    Writer w;
    w.U64(ts_us);
    w.U8(f.df);
    w.U8((f.len_bytes == 14 ? 1 : 0) | (f.flipped_bits ? 2 : 0) | (f.from_retry ? 4 : 0) |
         ((!f.counts_as_squitter && !f.counts_as_extended) ? 8 : 0));
    w.U8(f.flipped_bits);
    w.U16((uint16_t)f.rssi_dbm);
    w.U16(rssi_mv);
    w.U16(rx::NoiseFloorMilliVolts());
    w.U24(f.icao);
    w.U8(f.tc);
    w.U8(f.len_bytes);
    w.Bytes(f.bytes, f.len_bytes);
    w.U16(f.updated);
    const mode_s::Aircraft* a = g_decoder.Find(f.icao);
    if (a && f.updated) {
        if (f.updated & mode_s::kUpdIdent) { char cs[8] = {0}; memcpy(cs, a->callsign, 8); w.Bytes(cs, 8); }
        if (f.updated & mode_s::kUpdAlt) w.U32((uint32_t)a->altitude_ft);
        if (f.updated & mode_s::kUpdPos) { w.U32((uint32_t)(int32_t)(a->lat * 1e7)); w.U32((uint32_t)(int32_t)(a->lon * 1e7)); }
        if (f.updated & mode_s::kUpdVel) {
            w.U16((uint16_t)(a->speed_kt * 10)); w.U16((uint16_t)(a->heading_deg * 100)); w.U8(a->speed_is_airspeed ? 1 : 0);
        }
        if (f.updated & mode_s::kUpdVrate) w.U16((uint16_t)(int16_t)a->vrate_fpm);
        if (f.updated & mode_s::kUpdSquawk) w.U16(a->squawk);
        if (f.updated & mode_s::kUpdEmergency) w.U8(a->emergency);
    }
    if (Send(kFrame, frame_seq++, w.buf, w.n, false)) st.frames_sent++;
    else { st.frames_dropped++; }
}

void SendBadFrame(const mode_s::Frame& f, uint64_t ts_us, uint16_t rssi_mv) {
    if (!g_cfg.bad_frames_enabled) return;
    Writer w;
    w.U64(ts_us);
    w.U8(f.df);
    w.U8(f.verdict == mode_s::Verdict::kBadCRC ? 1 : 2);  // 1 = CRC failed, 2 = address/parity from unknown aircraft
    w.U16((uint16_t)f.rssi_dbm);
    w.U16(rssi_mv);
    w.U8(f.len_bytes);
    w.Bytes(f.bytes, f.len_bytes);
    if (!Send(kBadFrame, misc_seq++, w.buf, w.n, true)) st.other_dropped++;
}

void SendEvent(EventCode code, uint32_t arg) {
    uint8_t p[5] = {code, (uint8_t)arg, (uint8_t)(arg >> 8), (uint8_t)(arg >> 16), (uint8_t)(arg >> 24)};
    if (!Send(kEvent, misc_seq++, p, 5, false)) st.other_dropped++;
}

uint32_t TxDropped() { return st.frames_dropped + st.other_dropped; }

}  // namespace proto
