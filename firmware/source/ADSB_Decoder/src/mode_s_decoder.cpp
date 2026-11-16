#pragma GCC diagnostic ignored "-Wformat-security"
#include "mode_s_decoder.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "fmt.h"

namespace mode_s {

namespace {
const char kCharset[] = "#ABCDEFGHIJKLMNOPQRSTUVWXYZ##### ###############0123456789######";

inline bool IsAddressParityDF(uint8_t df) { return df == 0 || df == 4 || df == 5 || df == 16 || df == 20 || df == 21; }

// Converts the 13 bit AC/ID field (C1 A1 C2 A2 C4 A4 X B1 D1 B2 D2 B4 D4, MSB first) to the "hex Gillham" layout in
// which A, B, C and D are one octal digit per nibble (so it doubles as the squawk code).
inline uint32_t Field13ToHexGillham(uint32_t f) {
    uint32_t h = 0;
    if (f & 0x1000) h |= 0x0010;  // C1
    if (f & 0x0800) h |= 0x1000;  // A1
    if (f & 0x0400) h |= 0x0020;  // C2
    if (f & 0x0200) h |= 0x2000;  // A2
    if (f & 0x0100) h |= 0x0040;  // C4
    if (f & 0x0080) h |= 0x4000;  // A4
    if (f & 0x0020) h |= 0x0100;  // B1
    if (f & 0x0010) h |= 0x0001;  // D1
    if (f & 0x0008) h |= 0x0200;  // B2
    if (f & 0x0004) h |= 0x0002;  // D2
    if (f & 0x0002) h |= 0x0400;  // B4
    if (f & 0x0001) h |= 0x0004;  // D4
    return h;
}

// Gillham (Mode C) code to altitude in hundreds of feet; -9999 if the code is invalid.
int GillhamToHundreds(uint32_t field13) {
    uint32_t a = Field13ToHexGillham(field13);
    if ((a & 0xFFFF8889) || (a & 0x00F0) == 0) return -9999;  // D1 set or C bits all zero is illegal
    uint32_t five_hundreds = 0, one_hundreds = 0;
    if (a & 0x0010) one_hundreds ^= 0x007;  // C1
    if (a & 0x0020) one_hundreds ^= 0x003;  // C2
    if (a & 0x0040) one_hundreds ^= 0x001;  // C4
    if ((one_hundreds & 5) == 5) one_hundreds ^= 2;  // 5 and 7 swap
    if (one_hundreds > 5) return -9999;
    if (a & 0x0002) five_hundreds ^= 0x0FF;  // D2
    if (a & 0x0004) five_hundreds ^= 0x07F;  // D4
    if (a & 0x1000) five_hundreds ^= 0x03F;  // A1
    if (a & 0x2000) five_hundreds ^= 0x01F;  // A2
    if (a & 0x4000) five_hundreds ^= 0x00F;  // A4
    if (a & 0x0100) five_hundreds ^= 0x007;  // B1
    if (a & 0x0200) five_hundreds ^= 0x003;  // B2
    if (a & 0x0400) five_hundreds ^= 0x001;  // B4
    if (five_hundreds & 1) one_hundreds = 6 - one_hundreds;
    return static_cast<int>(five_hundreds * 5 + one_hundreds) - 13;
}
}  // namespace

// Remainder of the whole message T(x) mod G(x) (same as mode_s_soft_demod::CRC24Remainder, but on a byte array):
// 0 for an intact DF17/18, the interrogator code for a DF11, the sender's address for address/parity formats.
uint32_t Crc24Bytes(const uint8_t* bytes, int len_bytes) {
    uint32_t reg = 0;
    for (int i = 0; i < len_bytes; i++) {
        for (int b = 7; b >= 0; b--) {
            reg = (reg << 1) | ((bytes[i] >> b) & 1);
            if (reg & 0x1000000) reg ^= mode_s_soft_demod::kCRC24Generator;
        }
    }
    return reg;
}

int NL(double lat) {
    if (lat < 0) lat = -lat;
    if (lat == 0) return 59;
    if (lat == 87) return 2;
    if (lat > 87) return 1;
    const double nz = 15.0;
    double a = 1.0 - cos(M_PI / (2.0 * nz));
    double b = cos(M_PI / 180.0 * lat);
    b *= b;
    return static_cast<int>(floor(2.0 * M_PI / acos(1.0 - a / b)));
}

static double Mod(double x, double y) { return x - y * floor(x / y); }

bool GlobalCPR(uint32_t lat_e, uint32_t lon_e, uint32_t lat_o, uint32_t lon_o, bool odd_is_newer, double& lat,
               double& lon) {
    const double scale = 131072.0;  // 2^17
    double cle = lat_e / scale, clo = lat_o / scale;
    double j = floor(59.0 * cle - 60.0 * clo + 0.5);
    double lat_even = (360.0 / 60.0) * (Mod(j, 60) + cle);
    double lat_odd = (360.0 / 59.0) * (Mod(j, 59) + clo);
    if (lat_even >= 270) lat_even -= 360;
    if (lat_odd >= 270) lat_odd -= 360;
    if (NL(lat_even) != NL(lat_odd)) return false;  // Aircraft crossed an NL zone between the two frames.
    double cloe = lon_e / scale, cloo = lon_o / scale;
    if (odd_is_newer) {
        int nl = NL(lat_odd);
        int ni = nl - 1 > 1 ? nl - 1 : 1;
        double m = floor(cloe * (nl - 1) - cloo * nl + 0.5);
        lon = (360.0 / ni) * (Mod(m, ni) + cloo);
        lat = lat_odd;
    } else {
        int nl = NL(lat_even);
        int ni = nl > 1 ? nl : 1;
        double m = floor(cloe * (nl - 1) - cloo * nl + 0.5);
        lon = (360.0 / ni) * (Mod(m, ni) + cloe);
        lat = lat_even;
    }
    if (lon >= 180) lon -= 360;
    return lat >= -90 && lat <= 90;
}

int GillhamAltitudeHundreds(uint32_t field13) { return GillhamToHundreds(field13); }

int DecodeAltitude12(uint32_t ac12) {
    if (ac12 == 0) return -99999;
    if (ac12 & 0x10) {  // Q bit: 25 ft steps
        uint32_t n = ((ac12 & 0xFE0) >> 1) | (ac12 & 0xF);
        return static_cast<int>(n) * 25 - 1000;
    }
    // Q = 0: Gillham code, 100 ft steps. Rebuild the 13 bit AC field (M bit = 0) and decode.
    uint32_t ac13 = ((ac12 & 0xFC0) << 1) | (ac12 & 0x3F);
    int h = GillhamToHundreds(ac13);
    return h == -9999 ? -99999 : h * 100;
}

int DecodeAltitude13(uint32_t ac13) {
    if (ac13 == 0) return -99999;
    if (ac13 & 0x40) return -99999;  // M bit set: metric altitude, not decoded
    if (ac13 & 0x10) {               // Q bit
        uint32_t n = ((ac13 & 0x1F80) >> 2) | ((ac13 & 0x20) >> 1) | (ac13 & 0xF);
        return static_cast<int>(n) * 25 - 1000;
    }
    int h = GillhamToHundreds(ac13);
    return h == -9999 ? -99999 : h * 100;
}

Aircraft* Decoder::FindOrCreate(uint32_t icao, uint32_t now_ms, bool create) {
    Aircraft* free_slot = nullptr;
    Aircraft* oldest = &table_[0];
    for (auto& a : table_) {
        if (a.icao == icao) return &a;
        if (a.icao == 0 && !free_slot) free_slot = &a;
        if (a.last_seen_ms < oldest->last_seen_ms) oldest = &a;
    }
    if (!create) return nullptr;
    Aircraft* slot = free_slot ? free_slot : oldest;
    *slot = Aircraft();
    slot->icao = icao;
    slot->last_seen_ms = now_ms;
    return slot;
}

const Aircraft* Decoder::Find(uint32_t icao) const {
    for (const auto& a : table_) if (a.icao == icao) return &a;
    return nullptr;
}

int Decoder::NumAircraft() const {
    int n = 0;
    for (const auto& a : table_) n += a.icao != 0;
    return n;
}
int Decoder::NumWithPosition() const {
    int n = 0;
    for (const auto& a : table_) n += a.icao != 0 && a.has_position;
    return n;
}

void Decoder::Prune(uint32_t now_ms) {
    for (auto& a : table_) {
        if (a.icao != 0 && now_ms - a.last_seen_ms > cfg::kAircraftTimeoutMs) a = Aircraft();
    }
}

Frame Decoder::Ingest(const mode_s_soft_demod::Result& r, int16_t rssi_dbm, uint32_t now_ms) {
    Frame f;
    f.len_bytes = r.len_bits / 8;
    f.rssi_dbm = rssi_dbm;
    f.flipped_bits = r.num_flipped_bits;
    f.retries = r.num_retries;
    f.from_retry = r.retry_validated;
    if (f.len_bytes != 7 && f.len_bytes != 14) return f;
    for (int i = 0; i < f.len_bytes; i++) f.bytes[i] = (r.buffer[i >> 2] >> (24 - 8 * (i & 3))) & 0xFF;
    f.df = f.bytes[0] >> 3;
    uint32_t remainder = Crc24Bytes(f.bytes, f.len_bytes);

    if (f.df == 11) {
        // DF11 all-call replies carry an interrogator code in the low 7 bits of the parity field.
        if (f.len_bytes != 7 || remainder >= 0x80) { f.verdict = Verdict::kBadCRC; return f; }
        f.icao = (f.bytes[1] << 16) | (f.bytes[2] << 8) | f.bytes[3];
        f.verdict = Verdict::kValid;
        f.counts_as_squitter = true;
        Aircraft* a = FindOrCreate(f.icao, now_ms, true);
        a->last_seen_ms = now_ms; a->messages++; a->last_rssi_dbm = rssi_dbm;
        return f;
    }
    if (f.df == 17 || f.df == 18) {
        if (f.len_bytes != 14 || remainder != 0) { f.verdict = Verdict::kBadCRC; return f; }
        f.icao = (f.bytes[1] << 16) | (f.bytes[2] << 8) | f.bytes[3];
        f.verdict = Verdict::kValid;
        f.counts_as_extended = true;
        Aircraft* a = FindOrCreate(f.icao, now_ms, true);
        a->last_seen_ms = now_ms; a->messages++; a->last_rssi_dbm = rssi_dbm;
        uint8_t cf = f.bytes[0] & 7;
        if (f.df == 17 || cf == 0 || cf == 1 || cf == 6) DecodeExtendedSquitter(f, *a, now_ms);
        return f;
    }
    if (IsAddressParityDF(f.df)) {
        // The parity field is XORed with the sender's address: the remainder IS the address. It is only believable if
        // that aircraft is already known from a CRC-protected frame, otherwise any noise burst would pass.
        if ((f.df == 0 || f.df == 4 || f.df == 5) != (f.len_bytes == 7)) { f.verdict = Verdict::kIgnored; return f; }
        Aircraft* a = FindOrCreate(remainder, now_ms, false);
        if (!a) { f.verdict = Verdict::kUnknownAddress; f.icao = remainder; return f; }
        f.icao = remainder;
        f.verdict = Verdict::kValid;
        a->last_seen_ms = now_ms; a->messages++; a->last_rssi_dbm = rssi_dbm;
        uint32_t field = ((f.bytes[2] & 0x1F) << 8) | f.bytes[3];  // AC13 / ID13
        if (f.df == 0 || f.df == 4 || f.df == 20) {
            int alt = DecodeAltitude13(field);
            if (alt != -99999) { a->altitude_ft = alt; a->has_altitude = true; f.updated |= kUpdAlt; }
        } else if (f.df == 5 || f.df == 21) {
            uint32_t h = Field13ToHexGillham(field);  // one octal digit per nibble = the squawk
            a->squawk = ((h >> 12) & 7) * 1000 + ((h >> 8) & 7) * 100 + ((h >> 4) & 7) * 10 + (h & 7);
            a->has_squawk = true;
            f.updated |= kUpdSquawk;
        }
        return f;
    }
    f.verdict = Verdict::kIgnored;  // DF 1-3, 6-10, 12-15, 19, 22-31: unused or can't be validated
    return f;
}

void Decoder::DecodeExtendedSquitter(Frame& f, Aircraft& a, uint32_t now_ms) {
    const uint8_t* me = &f.bytes[4];
    int tc = me[0] >> 3;
    f.tc = tc;
    if (tc >= 1 && tc <= 4) {  // Aircraft identification
        uint64_t bits = 0;
        for (int i = 1; i <= 6; i++) bits = (bits << 8) | me[i];
        char cs[9];
        for (int i = 0; i < 8; i++) cs[i] = kCharset[(bits >> (42 - 6 * i)) & 0x3F];
        cs[8] = 0;
        for (int i = 7; i >= 0 && (cs[i] == ' ' || cs[i] == '#'); i--) cs[i] = 0;
        memcpy(a.callsign, cs, 9);
        f.updated |= kUpdIdent;
    } else if ((tc >= 9 && tc <= 18) || (tc >= 20 && tc <= 22)) {  // Airborne position
        if (tc <= 18) {
            int alt = DecodeAltitude12((me[1] << 4) | (me[2] >> 4));
            if (alt != -99999) { a.altitude_ft = alt; a.has_altitude = true; f.updated |= kUpdAlt; }
        }
        int odd = (me[2] >> 2) & 1;
        a.cpr_lat[odd] = ((me[2] & 3) << 15) | (me[3] << 7) | (me[4] >> 1);
        a.cpr_lon[odd] = ((me[4] & 1) << 16) | (me[5] << 8) | me[6];
        a.cpr_time_ms[odd] = now_ms;
        a.cpr_valid[odd] = true;
        if (a.cpr_valid[0] && a.cpr_valid[1]) {
            uint32_t dt = a.cpr_time_ms[0] > a.cpr_time_ms[1] ? a.cpr_time_ms[0] - a.cpr_time_ms[1]
                                                               : a.cpr_time_ms[1] - a.cpr_time_ms[0];
            if (dt <= cfg::kCPRPairMaxAgeMs) {
                double lat, lon;
                if (GlobalCPR(a.cpr_lat[0], a.cpr_lon[0], a.cpr_lat[1], a.cpr_lon[1],
                              a.cpr_time_ms[1] >= a.cpr_time_ms[0], lat, lon)) {
                    a.lat = lat; a.lon = lon; a.has_position = true; f.updated |= kUpdPos;
                }
            }
        }
    } else if (tc == 19) {  // Airborne velocity
        int st = me[0] & 7;
        int vr_sign = (me[4] & 0x08) >> 3;
        int vr_raw = ((me[4] & 7) << 6) | (me[5] >> 2);
        if (st == 1 || st == 2) {  // ground speed + track
            int ew_sign = (me[1] & 0x04) >> 2;
            int ew_raw = ((me[1] & 3) << 8) | me[2];
            int ns_sign = (me[3] & 0x80) >> 7;
            int ns_raw = ((me[3] & 0x7F) << 3) | (me[4] >> 5);
            if (ew_raw && ns_raw) {
                int mult = st == 2 ? 4 : 1;
                double ew = (ew_raw - 1) * mult * (ew_sign ? -1 : 1);
                double ns = (ns_raw - 1) * mult * (ns_sign ? -1 : 1);
                a.speed_kt = static_cast<float>(sqrt(ew * ew + ns * ns));
                double hdg = atan2(ew, ns) * 180.0 / M_PI;
                if (hdg < 0) hdg += 360;
                a.heading_deg = static_cast<float>(hdg);
                a.has_velocity = true;
                a.speed_is_airspeed = false;
                f.updated |= kUpdVel;
            }
        } else if (st == 3 || st == 4) {  // airspeed + magnetic heading (no GPS velocity)
            if (me[1] & 0x04) {
                a.heading_deg = static_cast<float>((((me[1] & 3) << 8) | me[2]) * 360.0 / 1024.0);
                int as_raw = ((me[3] & 0x7F) << 3) | (me[4] >> 5);
                if (as_raw) {
                    a.speed_kt = static_cast<float>((as_raw - 1) * (st == 4 ? 4 : 1));
                    a.has_velocity = true;
                    a.speed_is_airspeed = true;
                    f.updated |= kUpdVel;
                }
            }
        }
        if (vr_raw) {
            a.vrate_fpm = (vr_raw - 1) * 64 * (vr_sign ? -1 : 1);
            f.updated |= kUpdVrate;
        }
    } else if (tc == 28 && (me[0] & 7) == 1) {  // Aircraft status: emergency state + squawk
        a.emergency = (me[1] >> 5) & 7;
        uint32_t h = Field13ToHexGillham(((me[1] & 0x1F) << 8) | me[2]);
        a.squawk = ((h >> 12) & 7) * 1000 + ((h >> 8) & 7) * 100 + ((h >> 4) & 7) * 10 + (h & 7);
        a.has_squawk = true;
        f.updated |= kUpdEmergency | kUpdSquawk;
    }
}

int Decoder::Describe(const Frame& f, char* out, int n) const {
    const Aircraft* a = Find(f.icao);
    int w = snprintf(out, n, "DF%-2u ICAO=%06lX rssi=%ddBm", f.df, (unsigned long)f.icao, f.rssi_dbm);
    auto add = [&](const char* fmt, auto... args) {
        if (w < n - 1) w += snprintf(out + w, n - w, fmt, args...);
    };
    if (f.flipped_bits) add(" fixed=%ubit", f.flipped_bits);
    if (f.from_retry) add(" retry-ok");
    if (f.verdict != Verdict::kValid) return w;
    const uint8_t* me = &f.bytes[4];
    switch (f.df) {
        case 11: add(" all-call reply"); break;
        case 0: case 4: case 20:
            if (a && a->has_altitude) add(" alt=%dft", (int)a->altitude_ft);
            break;
        case 5: case 21:
            if (a && a->has_squawk) add(" squawk=%04u", a->squawk);
            break;
        case 17: case 18: {
            int tc = me[0] >> 3;
            add(" TC%d", tc);
            if (!a) break;
            if (tc >= 1 && tc <= 4) add(" ident=\"%s\"", a->callsign);
            else if ((tc >= 9 && tc <= 18) || (tc >= 20 && tc <= 22)) {
                if (tc <= 18 && a->has_altitude) add(" alt=%dft", (int)a->altitude_ft);
                add(" cpr=%s", ((me[2] >> 2) & 1) ? "odd" : "even");
                if (a->has_position) add(" pos=%s,%s", fx(a->lat, 5), fx(a->lon, 5));
            } else if (tc == 19) {
                if (a->has_velocity) add(" %s=%skt hdg=%s vrate=%dfpm", a->speed_is_airspeed ? "airspeed" : "speed", fx(a->speed_kt, 0), fx(a->heading_deg, 1), a->vrate_fpm);
            } else if (tc >= 5 && tc <= 8) add(" surface position (not decoded)");
            else if (tc == 28) { add(" aircraft status"); if (a->emergency) add(" EMERGENCY=%u", a->emergency); if (a->has_squawk) add(" squawk=%04u", a->squawk); }
            else if (tc == 29 || tc == 31) add(" target state / operational status");
            break;
        }
        default: break;
    }
    return w;
}

}  // namespace mode_s
