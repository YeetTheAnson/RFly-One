// Host-side unit test: synthesizes the 12 MHz comparator sample stream of known ADS-B frames, runs it through the same
// soft demodulator and decoder that the firmware uses, and checks the results.
//   g++ -std=c++17 -O1 -Iinclude -Isrc test/host/test_decode.cpp src/mode_s_soft_demod.cpp src/mode_s_decoder.cpp -o test_decode
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <algorithm>
#include <random>
#include <vector>

#include "mode_s_decoder.h"
#include "mode_s_soft_demod.h"

using namespace mode_s_soft_demod;

static int g_fail = 0, g_pass = 0;
#define CHECK(cond, ...) do { if (cond) g_pass++; else { g_fail++; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static std::vector<uint8_t> HexToBytes(const char* hex) {
    std::vector<uint8_t> v;
    for (size_t i = 0; hex[i] && hex[i + 1]; i += 2) { unsigned b; sscanf(hex + i, "%2x", &b); v.push_back(b); }
    return v;
}

struct Wave { uint32_t words[kCaptureWords]; };

// lead: samples before the first data bit. jitter: random +-edge shift in samples. glitches: random flipped samples.
static Wave Synthesize(const std::vector<uint8_t>& msg, int lead, std::mt19937& rng, int jitter = 0, int glitches = 0,
                       int stretch = 0) {
    std::vector<uint8_t> s(kCaptureWords * 32, 0);
    int nbits = (int)msg.size() * 8;
    for (int n = 0; n < nbits; n++) {
        bool bit = (msg[n / 8] >> (7 - (n % 8))) & 1;
        int base = lead + n * 12;
        int j0 = jitter ? (int)(rng() % (2 * jitter + 1)) - jitter : 0;  // pulse start shift
        int on = base + (bit ? 0 : 6) + j0 - stretch;
        int off = on + 6 + stretch * 2;
        for (int i = std::max(on, 0); i < off && i < (int)s.size(); i++) s[i] = 1;
    }
    for (int g = 0; g < glitches; g++) { int i = rng() % (lead + nbits * 12); s[i] ^= 1; }
    Wave w; memset(&w, 0, sizeof w);
    for (size_t i = 0; i < s.size(); i++) if (s[i]) w.words[i / 32] |= 1u << (31 - (i % 32));
    return w;
}

static bool Run(const char* hex, int lead, std::mt19937& rng, mode_s_soft_demod::Result& r, int jitter = 0,
                int glitches = 0, int stretch = 0) {
    auto msg = HexToBytes(hex);
    Wave w = Synthesize(msg, lead, rng, jitter, glitches, stretch);
    uint16_t words = msg.size() == 7 ? kShortCaptureWords : kCaptureWords;
    return Demodulate(w.words, words, r, true);
}

int main() {
    std::mt19937 rng(1234);
    const char* kIdent = "8D4840D6202CC371C32CE0576098";
    const char* kPosEven = "8D40621D58C382D690C8AC2863A7";
    const char* kPosOdd = "8D40621D58C386435CC412692AD6";
    const char* kVel = "8D485020994409940838175B284F";

    // --- CRC ---
    for (const char* h : {kIdent, kPosEven, kPosOdd, kVel}) {
        auto m = HexToBytes(h);
        CHECK(mode_s::Crc24Bytes(m.data(), (int)m.size()) == 0, "CRC of %s is not 0", h);
    }
    {   // The word based CRC in the demodulator must agree with the byte based one.
        mode_s_soft_demod::Result r; Run(kIdent, 6, rng, r);
        CHECK(CRC24Remainder(r.buffer, r.len_bits) == 0, "word CRC");
    }

    // --- Demodulation at every plausible start offset ---
    for (int lead = 3; lead <= 8; lead++) {
        mode_s_soft_demod::Result r;
        bool ok = Run(kIdent, lead, rng, r);
        auto m = HexToBytes(kIdent);
        bool same = ok && r.len_bits == 112 && CRC24Remainder(r.buffer, 112) == 0;
        CHECK(same, "clean demod lead=%d ok=%d len=%d", lead, ok, r.len_bits);
        if (same) CHECK(r.buffer[0] == 0x8D4840D6u, "payload word0 lead=%d %08x", lead, r.buffer[0]);
    }

    // --- Short (56 bit) message: DF11 all-call reply for ICAO 4840D6, built with a correct CRC (II = 0) ---
    {
        std::vector<uint8_t> m = {0x5D, 0x48, 0x40, 0xD6, 0, 0, 0};
        uint32_t crc = mode_s::Crc24Bytes(m.data(), 7);  // remainder with zero parity = the parity to append
        m[4] = crc >> 16; m[5] = crc >> 8; m[6] = crc;
        CHECK(mode_s::Crc24Bytes(m.data(), 7) == 0, "short crc");
        char hex[20]; for (int i = 0; i < 7; i++) sprintf(hex + 2 * i, "%02X", m[i]);
        mode_s_soft_demod::Result r;
        bool ok = Run(hex, 5, rng, r);
        CHECK(ok && r.len_bits == 56, "short demod ok=%d len=%d", ok, r.len_bits);
        mode_s::Decoder d;
        auto f = d.Ingest(r, -60, 1000);
        CHECK(f.verdict == mode_s::Verdict::kValid && f.df == 11 && f.icao == 0x4840D6, "DF11 decode df=%d icao=%06x", f.df, f.icao);
    }

    // --- DF11 with a non-zero interrogator code (II = 5) must still be accepted ---
    {
        std::vector<uint8_t> m = {0x5D, 0x48, 0x40, 0xD6, 0, 0, 0};
        uint32_t crc = mode_s::Crc24Bytes(m.data(), 7) ^ 5;
        m[4] = crc >> 16; m[5] = crc >> 8; m[6] = crc;
        char hex[20]; for (int i = 0; i < 7; i++) sprintf(hex + 2 * i, "%02X", m[i]);
        mode_s_soft_demod::Result r; Run(hex, 5, rng, r);
        uint32_t word_rem = CRC24Remainder(r.buffer, 56), byte_rem = mode_s::Crc24Bytes(m.data(), 7);
        CHECK(word_rem == byte_rem && byte_rem == 5, "word crc %06x byte crc %06x", word_rem, byte_rem);
        mode_s::Decoder d; auto f = d.Ingest(r, -60, 1);
        CHECK(f.verdict == mode_s::Verdict::kValid, "DF11 with II code, verdict %d", (int)f.verdict);
    }

    // --- Decoder: identification, CPR, velocity ---
    {
        mode_s::Decoder d;
        auto feed = [&](const char* hex, uint32_t t) {
            mode_s_soft_demod::Result r; Run(hex, 5, rng, r);
            return d.Ingest(r, -55, t);
        };
        auto f = feed(kIdent, 100);
        CHECK(f.verdict == mode_s::Verdict::kValid && f.df == 17 && f.icao == 0x4840D6, "ident frame");
        const mode_s::Aircraft* a = d.Find(0x4840D6);
        CHECK(a && strcmp(a->callsign, "KLM1023") == 0, "callsign '%s'", a ? a->callsign : "(none)");
        char line[200]; d.Describe(f, line, sizeof line); printf("  %s\n", line);

        f = feed(kPosOdd, 200); f = feed(kPosEven, 300);  // even newest -> position from the even frame
        a = d.Find(0x40621D);
        CHECK(a && a->has_altitude && a->altitude_ft == 38000, "altitude %d", a ? a->altitude_ft : -1);
        CHECK(a && a->has_position && fabs(a->lat - 52.25720) < 1e-3 && fabs(a->lon - 3.91937) < 1e-3, "CPR pos %.5f %.5f",
              a ? a->lat : 0, a ? a->lon : 0);
        d.Describe(f, line, sizeof line); printf("  %s\n", line);
        f = feed(kPosOdd, 350);  // odd newest -> position from the odd frame (slightly further along the track)
        CHECK(a->has_position && fabs(a->lat - 52.26578) < 1e-3 && fabs(a->lon - 3.93891) < 1e-3, "odd-newest pos %.5f %.5f", a->lat, a->lon);

        f = feed(kVel, 400);
        a = d.Find(0x485020);
        CHECK(a && a->has_velocity && fabs(a->speed_kt - 159.2) < 0.5 && fabs(a->heading_deg - 182.88) < 0.1 && a->vrate_fpm == -832,
              "velocity %.1f kt %.2f deg %d fpm", a ? a->speed_kt : 0, a ? a->heading_deg : 0, a ? a->vrate_fpm : 0);
        d.Describe(f, line, sizeof line); printf("  %s\n", line);
    }

    // --- Address/parity formats are only accepted for known aircraft ---
    {
        mode_s::Decoder d;
        // DF4 (surveillance altitude reply), 38000 ft (Q bit set), parity = ICAO 4840D6.
        std::vector<uint8_t> m = {0x20, 0x00, 0x00, 0x00, 0, 0, 0};
        uint32_t n = (38000 + 1000) / 25;  // 1560
        // AC13 = [n10..n5] M=0 [n4] Q=1 [n3..n0]
        uint32_t ac13 = ((n >> 5) << 7) | (((n >> 4) & 1) << 5) | 0x10 | (n & 0xF);
        CHECK(mode_s::DecodeAltitude13(ac13) == 38000, "ac13 round trip %d", mode_s::DecodeAltitude13(ac13));
        m[2] = (ac13 >> 8) & 0x1F; m[3] = ac13 & 0xFF;
        uint32_t crc = mode_s::Crc24Bytes(m.data(), 7) ^ 0x4840D6;  // parity overlaid with the ICAO address
        m[4] = crc >> 16; m[5] = crc >> 8; m[6] = crc;
        char hex[20]; for (int i = 0; i < 7; i++) sprintf(hex + 2 * i, "%02X", m[i]);
        mode_s_soft_demod::Result r;
        Run(hex, 5, rng, r);
        auto f = d.Ingest(r, -60, 10);
        CHECK(f.verdict == mode_s::Verdict::kUnknownAddress, "unknown aircraft must not be accepted (verdict %d)", (int)f.verdict);
        mode_s_soft_demod::Result r2; Run(kIdent, 5, rng, r2); d.Ingest(r2, -60, 20);  // makes 4840D6 known
        f = d.Ingest(r, -60, 30);
        CHECK(f.verdict == mode_s::Verdict::kValid && f.icao == 0x4840D6, "known aircraft accepted (verdict %d icao %06x)", (int)f.verdict, f.icao);
        const mode_s::Aircraft* a = d.Find(0x4840D6);
        CHECK(a && a->has_altitude && a->altitude_ft == 38000, "DF4 altitude");
    }

    // --- Gillham gray code sanity: valid codes sorted by altitude must be adjacent in exactly one bit ---
    {
        std::vector<std::pair<int, uint32_t>> v;
        for (uint32_t f = 0; f < 0x2000; f++) {
            if (f & 0x50) continue;  // skip X/M and Q-ish bits: only genuine Gillham patterns
            int h = mode_s::GillhamAltitudeHundreds(f);
            if (h != -9999) v.push_back({h, f});
        }
        std::sort(v.begin(), v.end());
        int bad = 0, dups = 0;
        for (size_t i = 1; i < v.size(); i++) {
            if (v[i].first == v[i - 1].first) { dups++; continue; }
            if (v[i].first - v[i - 1].first != 1) bad++;
            else if (__builtin_popcount(v[i].second ^ v[i - 1].second) != 1) bad++;
        }
        CHECK(v.size() > 1000 && bad == 0 && dups == 0, "gillham: %zu codes, %d non-gray steps, %d duplicates", v.size(), bad, dups);
    }

    // --- Robustness: jitter, glitches, bit repair ---
    {
        int ok = 0, total = 0, fixed = 0;
        for (int t = 0; t < 400; t++) {
            mode_s_soft_demod::Result r;
            Run(kPosEven, 4 + (int)(rng() % 3), rng, r, 0, 2, (int)(rng() % 2));
            total++;
            if (r.len_bits == 112 && CRC24Remainder(r.buffer, 112) == 0) { ok++; fixed += r.num_flipped_bits > 0 || r.retry_validated; }
        }
        printf("  2 random glitches + width variation: %d/%d decoded (%d needed fixing/retry)\n", ok, total, fixed);
        CHECK(ok > total * 0.9, "glitch robustness %d/%d", ok, total);
    }
    {
        int ok = 0, total = 0;
        for (int t = 0; t < 300; t++) {
            mode_s_soft_demod::Result r;
            Run(kVel, 5, rng, r, 1, 0, 0);
            total++;
            if (r.len_bits == 112 && CRC24Remainder(r.buffer, 112) == 0) ok++;
        }
        printf("  +-1 sample edge jitter: %d/%d decoded\n", ok, total);
        CHECK(ok > total * 0.6, "jitter robustness %d/%d", ok, total);
    }
    {   // CRC guided repair: make 1 or 2 bits read wrong with low confidence (3 HI samples in the wrong chip, 2 in the right one).
        for (int nflip = 1; nflip <= 2; nflip++) {
            int repaired = 0, total = 0;
            for (int t = 0; t < 100; t++) {
                auto msg = HexToBytes(kPosEven);
                Wave w = Synthesize(msg, 5, rng);
                int bits[2] = {(int)(8 + rng() % 90), (int)(8 + rng() % 90)};
                if (nflip == 2 && bits[0] == bits[1]) bits[1]++;
                for (int k = 0; k < nflip; k++) {
                    int n = bits[k];
                    bool bit = (msg[n / 8] >> (7 - n % 8)) & 1;
                    int base = 5 + n * 12;
                    for (int i = 0; i < 12; i++) w.words[(base + i) / 32] &= ~(1u << (31 - ((base + i) % 32)));
                    int wrong = base + (bit ? 6 : 0), right = base + (bit ? 0 : 6);
                    for (int i = 0; i < 3; i++) w.words[(wrong + i) / 32] |= 1u << (31 - ((wrong + i) % 32));
                    for (int i = 0; i < 2; i++) w.words[(right + i) / 32] |= 1u << (31 - ((right + i) % 32));
                }
                mode_s_soft_demod::Result r;
                Demodulate(w.words, kCaptureWords, r, true);
                total++;
                if (r.len_bits == 112 && CRC24Remainder(r.buffer, 112) == 0 && r.buffer[0] == 0x8D40621Du) repaired++;
            }
            printf("  %d weak wrong bit(s): %d/%d repaired by the CRC guided fix\n", nflip, repaired, total);
            CHECK(repaired >= total * 0.95, "repair of %d bits: %d/%d", nflip, repaired, total);
        }
    }
    {   // Pure noise must not produce frames that pass CRC.
        int false_pos = 0;
        for (int t = 0; t < 3000; t++) {
            Wave w; for (auto& x : w.words) x = rng() & rng();  // ~25% HI random samples
            mode_s_soft_demod::Result r;
            if (Demodulate(w.words, kCaptureWords, r, true) && r.len_bits) {
                mode_s::Decoder d;
                auto f = d.Ingest(r, -90, 1);
                if (f.verdict == mode_s::Verdict::kValid) false_pos++;
            }
        }
        CHECK(false_pos == 0, "noise produced %d CRC-valid frames", false_pos);
    }

    printf("%d checks passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
