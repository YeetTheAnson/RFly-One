// Mode S / ADS-B message decoding and a small aircraft table. Pure C++ (no hardware), so it is unit tested on the PC.
#pragma once
#include <stdint.h>

#include "config.h"
#include "mode_s_soft_demod.h"

namespace mode_s {

struct Aircraft {
    uint32_t icao = 0;  // 0 = free slot
    uint32_t last_seen_ms = 0;
    uint32_t messages = 0;
    char callsign[9] = {0};
    int32_t altitude_ft = 0;
    bool has_altitude = false;
    double lat = 0, lon = 0;
    bool has_position = false;
    uint16_t squawk = 0;
    bool has_squawk = false;
    float speed_kt = 0, heading_deg = 0;
    int vrate_fpm = 0;
    bool has_velocity = false;
    // Raw CPR frames for the global position decode.
    uint32_t cpr_lat[2] = {0, 0}, cpr_lon[2] = {0, 0};
    uint32_t cpr_time_ms[2] = {0, 0};
    bool cpr_valid[2] = {false, false};
    int16_t last_rssi_dbm = 0;
    bool speed_is_airspeed = false;  // velocity came from an airspeed (subtype 3/4) message: heading is magnetic
    uint8_t emergency = 0;           // 0 none, 1 general, 2 medical, 3 min fuel, 4 no comms, 5 unlawful, 6 downed
};

// Bits of Frame::updated: which decoded fields THIS frame carried.
enum Updated : uint16_t {
    kUpdIdent = 1, kUpdAlt = 2, kUpdPos = 4, kUpdVel = 8, kUpdVrate = 16, kUpdSquawk = 32, kUpdEmergency = 64,
};

enum class Verdict : uint8_t {
    kValid,           // CRC passed (DF11/17/18), or address/parity frame from a known aircraft
    kBadCRC,          // DF11/17/18 whose CRC failed even after the demodulator's bit fixing
    kUnknownAddress,  // address/parity format (DF0/4/5/16/20/21) whose address is not a known aircraft
    kIgnored,         // downlink format that is not used / can't be checked: almost certainly noise
};

struct Frame {
    uint8_t bytes[14] = {0};
    uint8_t len_bytes = 0;
    uint8_t df = 0;
    uint32_t icao = 0;
    Verdict verdict = Verdict::kIgnored;
    uint8_t flipped_bits = 0;
    uint8_t retries = 0;
    bool from_retry = false;
    int16_t rssi_dbm = 0;
    bool counts_as_squitter = false;  // DF11
    bool counts_as_extended = false;  // DF17/18
    uint8_t tc = 0;                   // ADS-B type code (DF17/18 only)
    uint16_t updated = 0;             // Updated bits
};

class Decoder {
   public:
    // Classifies a demodulated message and, if valid, updates the aircraft table. `now_ms` is a monotonic clock.
    Frame Ingest(const mode_s_soft_demod::Result& result, int16_t rssi_dbm, uint32_t now_ms);

    // Writes a one-line human readable description of a valid frame ("DF17 4840D6 IDENT KLM1023 ...").
    // Returns the length written. Uses the aircraft table, so call it right after Ingest().
    int Describe(const Frame& frame, char* out, int out_len) const;

    void Prune(uint32_t now_ms);
    const Aircraft* Table() const { return table_; }
    int NumAircraft() const;
    int NumWithPosition() const;
    const Aircraft* Find(uint32_t icao) const;

   private:
    Aircraft* FindOrCreate(uint32_t icao, uint32_t now_ms, bool create);
    void DecodeExtendedSquitter(Frame& f, Aircraft& a, uint32_t now_ms);
    Aircraft table_[cfg::kMaxAircraft];
};

// Helpers exposed for the unit tests.
int NL(double lat);
bool GlobalCPR(uint32_t lat_even, uint32_t lon_even, uint32_t lat_odd, uint32_t lon_odd, bool odd_is_newer,
               double& lat, double& lon);
int DecodeAltitude13(uint32_t ac13);  // Returns INT32_MIN-like sentinel (-99999) if invalid.
int DecodeAltitude12(uint32_t ac12);
int GillhamAltitudeHundreds(uint32_t field13);  // -9999 if invalid
uint32_t Crc24Bytes(const uint8_t* bytes, int len_bytes);

}  // namespace mode_s
