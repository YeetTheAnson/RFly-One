// ============================================================================
//  ESP32-S3 AVIONICS RADAR  (files: radar.ino, types.h, countries.h)
//  Arduino IDE: keep all three files in a folder named "radar".
//  Board: ESP32S3 Dev Module, PSRAM enabled (2MB is enough), USB CDC On Boot.
//  Core 0: IO task (GNSS, ADS-B, power MCU, IMU, mag, battery, calibration),
//          tile/asset decoder task, SPI flush task.
//  Core 1: UI/rendering (double buffered; flush overlaps next frame).
//  SD layout:  /maps/z/x/y.jpg (default)   /maps*/ extra map types
//              /airliner/AAA.jpg  (3-letter callsign prefix)   /flags/xx.jpg (ISO2)
// ============================================================================
#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <stdarg.h>
#include "FS.h"
#include "SD_MMC.h"
#include <Arduino_GFX_Library.h>
#include <SparkFun_BMI270_Arduino_Library.h>
#include <SparkFun_MMC5983MA_Arduino_Library.h>
#include <TinyGPSPlus.h>
#include <TJpg_Decoder.h>
#include "esp_heap_caps.h"
#include "types.h"
#include "countries.h"

// ============================================================================
// CONFIGURATION
// ============================================================================
#define TFT_IPS_MODE   false
#define MAP_COLOR_SWAP true
#define TFT_SPI_HZ     80000000      // drop to 40000000 if the display shows noise
#define TZ_OFFSET_SEC  (8 * 3600)    // GMT+8
#define MAG_DECLINATION_DEG 0.0f
#define DEFAULT_LAT    3.018
#define DEFAULT_LON    101.953
#define PRED_MAX_MS    30000         // keep dead-reckoning a plane for at most 30 s
#define STALE_MS       3000          // older than this = "predicted"
#define AUTO_ZOOM_MAX  13.0f
#define FIT_RANGE_NM   150.0f
#define AIRLINE_DIR    "/airliner"
#define FLAG_DIR       "/flags"

static const int8_t MAG_SRC[3] = {0, 1, 2};   // device axis d = MAG_SGN[d] * mag[MAG_SRC[d]]
static const int8_t MAG_SGN[3] = {1, 1, 1};

#define GNSS_RX_PIN 15
#define GNSS_TX_PIN 14
#define GNSS_BAUD   9600
#define ADSB_RX_PIN 47
#define ADSB_TX_PIN 48
#define ADSB_BAUD   921600
#define CH32_RX_PIN 21
#define CH32_TX_PIN 18
#define CH32_BAUD   115200
#define I2C_SDA 36
#define I2C_SCL 35
#define SDMMC_CLK 10
#define SDMMC_CMD 11
#define SDMMC_D0  9
#define SDMMC_D1  8
#define SDMMC_D2  12
#define SDMMC_D3  13
#define TFT_MOSI 42
#define TFT_MISO 39
#define TFT_SCK  41
#define TFT_CS   44
#define TFT_DC   43
#define TFT_LED  40
#define TFT_RST  38
#define BAT_PIN  6
#define BAT_DIV  ((7500.0f + 10000.0f) / 10000.0f)
#define STATUS_H 20
#define NAV_H    22

// ============================================================================
// PALETTE / HELPERS
// ============================================================================
constexpr uint16_t RGB(uint8_t r, uint8_t g, uint8_t b) { return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3); }
const uint16_t C_BLACK = 0x0000, C_WHITE = 0xFFFF;
const uint16_t C_BG = RGB(8, 12, 20), C_PANEL = RGB(16, 24, 38), C_LINE = RGB(60, 80, 110), C_DIM = RGB(130, 145, 165);
const uint16_t C_CYAN = RGB(0, 220, 255), C_ORANGE = RGB(255, 150, 0), C_GREEN = RGB(40, 230, 90), C_RED = RGB(255, 60, 60);
const uint16_t C_YELLOW = RGB(255, 230, 40), C_MAGENTA = RGB(255, 70, 220), C_SKY = RGB(40, 120, 220), C_GROUND = RGB(150, 90, 40);
const uint16_t C_MAPBG = RGB(24, 34, 46), C_GOLD = RGB(255, 200, 40), C_GHOST = RGB(170, 180, 200);
#define DEG2RAD 0.017453292519943295f
#define RAD2DEG 57.29577951308232f
static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }
static uint16_t lerp565(uint16_t a, uint16_t b, float t) {
  int ar = a >> 11, ag = (a >> 5) & 63, ab = a & 31, br = b >> 11, bg = (b >> 5) & 63, bb = b & 31;
  return (uint16_t)(((int)(ar + (br - ar) * t) << 11) | ((int)(ag + (bg - ag) * t) << 5) | (int)(ab + (bb - ab) * t));
}
static int32_t daysFromCivil(int y, int m, int d) {
  y -= (m <= 2);
  int era = (y >= 0 ? y : y - 399) / 400;
  unsigned yoe = (unsigned)(y - era * 400);
  unsigned mp = (m > 2) ? (unsigned)(m - 3) : (unsigned)(m + 9);
  unsigned doy = (153 * mp + 2) / 5 + d - 1;
  unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097 + (int32_t)doe - 719468;
}
static uint32_t civilToEpoch(int y, int m, int d, int hh, int mi, int ss) { return (uint32_t)((int64_t)daysFromCivil(y, m, d) * 86400LL + hh * 3600 + mi * 60 + ss); }
static void epochToCivil(uint32_t e, int &y, int &m, int &d, int &hh, int &mm, int &ss) {
  uint32_t days = e / 86400, rem = e % 86400;
  hh = rem / 3600; mm = (rem % 3600) / 60; ss = rem % 60;
  int32_t z = (int32_t)days + 719468;
  int32_t era = (z >= 0 ? z : z - 146096) / 146097;
  uint32_t doe = (uint32_t)(z - era * 146097);
  uint32_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  int32_t yy = (int32_t)yoe + era * 400;
  uint32_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  uint32_t mp = (5 * doy + 2) / 153;
  d = doy - (153 * mp + 2) / 5 + 1;
  m = mp < 10 ? mp + 3 : mp - 9;
  y = yy + (m <= 2);
}

// ============================================================================
// GLOBALS
// ============================================================================
Config cfg;
Preferences prefs;
static bool cfgDirty = false; static uint32_t cfgDirtyAt = 0;
volatile bool saveReq = false;
Snap S;                    // shared (IO task writes, protected by dataMux)
static Snap snap;          // UI copy
SemaphoreHandle_t dataMux, uartMux;
QueueHandle_t btnQ;
volatile bool shutdownReq = false;
volatile uint8_t calCmd = 0;   // 1 imu, 2 mag, 3 confirm, 4 cancel, 5 reset
HardwareSerial SerialGNSS(1), SerialADSB(2), SerialPower(0);
TinyGPSPlus gps;
BMI270 imu;
SFE_MMC5983MA mag;
TinyGPSCustom gsv0(gps, "GPGSV", 3), gsv1(gps, "GLGSV", 3), gsv2(gps, "GAGSV", 3), gsv3(gps, "GBGSV", 3), gsv4(gps, "BDGSV", 3), gsv5(gps, "GNGSV", 3);
static TinyGPSCustom *gsvs[6] = {&gsv0, &gsv1, &gsv2, &gsv3, &gsv4, &gsv5};
static int gsvVal[6]; static uint32_t gsvT[6];
static bool imuOk = false, magOk = false;
static uint32_t adsbPkts = 0, adsbLastPkt = 0;
static const char *ACC_PROMPT[6] = {
  "Lay FLAT, screen UP", "Lay FLAT, screen DOWN", "Hold UPRIGHT, top edge UP",
  "Hold UPSIDE-DOWN, top edge DOWN", "Stand on LEFT edge (right edge UP)", "Stand on RIGHT edge (left edge UP)"};

// tiles / assets
#define TILE_MAX_SLOTS 40
static TileSlot tiles[TILE_MAX_SLOTS]; static int nSlots = 0, tShift = 0, tileW = 256;
static TileKey wanted[24]; static volatile int nWanted = 0;
static TileKey missKeys[160]; static int missN = 0, missHead = 0;
static portMUX_TYPE tileSpin = portMUX_INITIALIZER_UNLOCKED;
static uint16_t *decodeDst = NULL; static int decodeW = 256, decodeH = 256;
static char mapDirs[8][20]; static int nMapSets = 0, curSet = 0; static int zMinSet[8], zMaxSet[8]; static bool setOk[8];
static int zMinAvail = 2, zMaxAvail = 18; static bool mapOk = false;
static volatile uint32_t tileLoads = 0, tileMisses = 0;
static Asset logoA = {0, "", NULL, 0, 0, 160, 64}, flagA = {0, "", NULL, 0, 0, 48, 36};
static char wantLogo[8] = "", wantFlag[8] = "";

// display
static Arduino_DataBus *bus; static Arduino_ST7789 *tft;
static FBCanvas *cvs[2] = {NULL, NULL}; static uint16_t *fbs[2];
static FBCanvas *G; static uint16_t *FB; static int SW = 240, SH = 320, curBuf = 0, orient = 0;
static SemaphoreHandle_t flushReq, flushDone; static FBCanvas *pendingCv;

// UI state
static const char *PAGE_NAMES[P_COUNT] = {"MAP", "INSTRUMENTS", "TRAFFIC", "STATUS", "SETTINGS"};
static uint8_t page = P_MAP, modeIdx = 0;
static uint32_t selIcao = 0, prevSel = 0, selFlashAt = 0; static bool followSel = false;
static int trafCursor = 0, setCursor = 0, detRow = 0;
static float setScrollCur = 0, detCur = 0;
static char toast[40] = ""; static uint32_t toastUntil = 0;
static float fps = 0;
static double mcx0 = 0, mcy0 = 0, mcLat = DEFAULT_LAT; static float mzoom = 11, mzoomT = 11; static bool mInit = false;
static double curRefLat = DEFAULT_LAT, curRefLon = DEFAULT_LON;
static float gHeading = 0, gPitch = 0, gRoll = 0, hSin = 0, hCos = 1; static bool gFlat = true;
static DispAc dac[MAX_AC]; static int ndac = 0; static Ord ord[MAX_AC]; static int nOrd = 0;
struct Sm { uint32_t icao; double lat, lon; bool seen; };
static Sm sm[MAX_AC];
static Card cards[MAX_AC];
static uint8_t btnMask = 0; static uint32_t downT[4], lastRep[4];
static bool okPending = false, okLongFired = false, okSuppress = false, pwrCombo = false; static uint32_t okClickT = 0;

// ============================================================================
// CONFIG
// ============================================================================
static void cfgDefaults() {
  memset(&cfg, 0, sizeof(cfg));
  cfg.magic = CFG_MAGIC; cfg.version = CFG_VER;
  cfg.bright = 80; cfg.rotOffset = 2; cfg.cards = 4; cfg.labels = 1; cfg.predict = 1; cfg.autoZoom = 1; cfg.zoomManual = 11.0f;
  for (int i = 0; i < 3; i++) { cfg.axMap[i] = i; cfg.axSgn[i] = 1; cfg.accScale[i] = 1; cfg.magScale[i] = 1; }
  strcpy(cfg.mapSet, "maps");
}
static void cfgLoad() {
  Config t;
  prefs.begin("radar", false);
  size_t n = prefs.getBytes("cfg", &t, sizeof(t));
  prefs.end();
  if (n == sizeof(t) && t.magic == CFG_MAGIC && t.version == CFG_VER) cfg = t; else cfgDefaults();
}
static void cfgSave() {
  Config t = cfg;
  prefs.begin("radar", false); prefs.putBytes("cfg", &t, sizeof(t)); prefs.end();
  cfgDirty = false; saveReq = false;
}
static void markCfg() { cfgDirty = true; cfgDirtyAt = millis(); }

// ============================================================================
// PROTOCOL HELPERS
// ============================================================================
static uint16_t crc16(const uint8_t *d, size_t n) {
  uint16_t c = 0xFFFF;
  for (size_t i = 0; i < n; i++) { c ^= (uint16_t)d[i] << 8; for (int j = 0; j < 8; j++) c = (c & 0x8000) ? (c << 1) ^ 0x1021 : (c << 1); }
  return c;
}
static size_t cobsDecode(const uint8_t *in, size_t len, uint8_t *out) {
  size_t r = 0, w = 0;
  while (r < len) {
    uint8_t code = in[r];
    if (r + code > len && code != 1) return 0;
    r++;
    for (uint8_t i = 1; i < code; i++) out[w++] = in[r++];
    if (code < 0xFF && r < len) out[w++] = 0;
  }
  return w;
}
static size_t cobsEncode(const uint8_t *in, size_t len, uint8_t *out) {
  size_t r = 0, w = 1, ci = 0; uint8_t code = 1;
  while (r < len) {
    if (in[r] == 0) { out[ci] = code; code = 1; ci = w++; r++; }
    else { out[w++] = in[r++]; code++; if (code == 0xFF) { out[ci] = code; code = 1; ci = w++; } }
  }
  out[ci] = code; out[w++] = 0; return w;
}
static void adsbSend(uint8_t type, const uint8_t *pl, uint8_t plen) {
  static uint8_t seq = 0;
  uint8_t fr[16], enc[24];
  fr[0] = type; fr[1] = seq++;
  if (plen) memcpy(fr + 2, pl, plen);
  uint16_t c = crc16(fr, 2 + plen);
  fr[2 + plen] = c & 0xFF; fr[3 + plen] = c >> 8;
  size_t n = cobsEncode(fr, 4 + plen, enc);
  xSemaphoreTake(uartMux, portMAX_DELAY); SerialADSB.write(enc, n); xSemaphoreGive(uartMux);
}
static void adsbSetCfg(uint8_t key, uint32_t v) {
  uint8_t p[5] = {key, (uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v >> 16), (uint8_t)(v >> 24)};
  adsbSend(0x84, p, 5);
}
static void adsbConfigure() {
  adsbSend(0x81, NULL, 0);
  adsbSetCfg(4, 250);
  adsbSetCfg(8, cfg.biasTee ? 1 : 0);
}
static void sendPower(const char *s) { xSemaphoreTake(uartMux, portMAX_DELAY); SerialPower.print(s); xSemaphoreGive(uartMux); }

// ============================================================================
// IO TASK: ADS-B
// ============================================================================
static uint32_t seenIcao[400]; static uint16_t seenNo[400]; static int seenN = 0; static uint16_t trackCounter = 0;
// Track number is bound to the unique ICAO address, assigned once per session.
static uint16_t trackNoFor(uint32_t icao) {
  for (int i = 0; i < seenN; i++) if (seenIcao[i] == icao) return seenNo[i];
  trackCounter = (trackCounter >= 999) ? 1 : trackCounter + 1;
  int i = (seenN < 400) ? seenN++ : (trackCounter % 400);
  seenIcao[i] = icao; seenNo[i] = trackCounter;
  return trackCounter;
}
static int acSlot(uint32_t icao) {
  int e = -1, old = 0; uint32_t oldest = 0xFFFFFFFF;
  for (int i = 0; i < MAX_AC; i++) {
    if (S.ac[i].active && S.ac[i].icao == icao) return i;
    if (!S.ac[i].active && e < 0) e = i;
    if (S.ac[i].lastSeen < oldest) { oldest = S.ac[i].lastSeen; old = i; }
  }
  int i = e >= 0 ? e : old;
  memset(&S.ac[i], 0, sizeof(Aircraft));
  S.ac[i].icao = icao; S.ac[i].active = true; S.ac[i].lastSeen = millis();
  S.ac[i].posMs = millis(); S.ac[i].hdgMs = millis();
  S.ac[i].trackNo = trackNoFor(icao);
  return i;
}
static void setCallsign(Aircraft &a, const uint8_t *c) {
  char t[9]; int n = 8;
  for (int i = 0; i < 8; i++) t[i] = (c[i] >= 32 && c[i] < 127) ? c[i] : ' ';
  t[8] = 0; while (n > 0 && t[n - 1] == ' ') t[--n] = 0;
  if (n > 0) { memcpy(a.callsign, t, 9); a.has |= 8; }
}
static inline int32_t rd32(const uint8_t *p) { return (int32_t)(p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24)); }
static inline uint16_t rd16(const uint8_t *p) { return p[0] | (p[1] << 8); }
static void setPos(Aircraft &a, int32_t la, int32_t lo) {
  if (la == 0 && lo == 0) return;
  if (!(a.has & 1) || a.lat != la || a.lon != lo) { a.lat = la; a.lon = lo; a.posMs = millis(); }
  a.has |= 1;
}
static void setVel(Aircraft &a, uint16_t spd, uint16_t hdg) {
  uint32_t now = millis();
  if (a.has & 4) {
    if (hdg != a.hdg) {
      float dh = fmodf((hdg - a.hdg) / 100.0f + 540.0f, 360.0f) - 180.0f;
      float dt = (now - a.hdgMs) / 1000.0f;
      if (dt > 0.3f && dt < 10.0f) { float tr = clampf(dh / dt, -8.0f, 8.0f); a.turn = a.turn * 0.5f + tr * 0.5f; }
      a.hdgMs = now;
    }
  } else a.hdgMs = now;
  a.spd = spd; a.hdg = hdg; a.has |= 4;
}
static void adsbProcess(uint8_t *d, size_t len) {
  if (len < 4) return;
  uint16_t rc = d[len - 2] | (d[len - 1] << 8);
  if (rc != crc16(d, len - 2)) return;
  uint8_t type = d[0]; uint8_t *p = &d[2]; size_t pl = len - 4;
  adsbPkts++; adsbLastPkt = millis();
  if (type == 0x01 && pl >= 24) {
    uint32_t icao = p[17] | (p[18] << 8) | (p[19] << 16);
    uint8_t rawLen = p[21];
    if (pl < (size_t)(24 + rawLen)) return;
    uint16_t mask = rd16(&p[22 + rawLen]);
    size_t ptr = 24 + rawLen;
    xSemaphoreTake(dataMux, portMAX_DELAY);
    Aircraft &a = S.ac[acSlot(icao)];
    a.lastSeen = millis(); a.rssi = (int16_t)rd16(&p[11]);
    if (p[20] >= 1 && p[20] <= 4 && rawLen >= 5) a.cat = (p[20] << 3) | (p[22 + 4] & 7);
    if (mask & 1) { if (ptr + 8 <= pl) setCallsign(a, p + ptr); ptr += 8; }
    if (mask & 2) { if (ptr + 4 <= pl) { a.alt = rd32(p + ptr); a.has |= 2; } ptr += 4; }
    if (mask & 4) { if (ptr + 8 <= pl) setPos(a, rd32(p + ptr), rd32(p + ptr + 4)); ptr += 8; }
    if (mask & 8) { if (ptr + 5 <= pl) setVel(a, rd16(p + ptr), rd16(p + ptr + 2)); ptr += 5; }
    if (mask & 16) { if (ptr + 2 <= pl) a.vrate = (int16_t)rd16(p + ptr); ptr += 2; }
    if (mask & 32) { if (ptr + 2 <= pl) a.squawk = rd16(p + ptr); ptr += 2; }
    if (mask & 64) { if (ptr + 1 <= pl) a.emerg = p[ptr]; ptr += 1; }
    xSemaphoreGive(dataMux);
  } else if (type == 0x03 && pl >= 45) {
    uint32_t icao = p[2] | (p[3] << 8) | (p[4] << 16);
    uint8_t valid = p[13];
    uint32_t age = (uint32_t)rd32(p + 35);
    xSemaphoreTake(dataMux, portMAX_DELAY);
    Aircraft &a = S.ac[acSlot(icao)];
    uint32_t now = millis(); a.lastSeen = (age < now) ? now - age : now;
    setCallsign(a, p + 5);
    if (valid & 1) { a.alt = rd32(p + 14); a.has |= 2; }
    if (valid & 2) setPos(a, rd32(p + 18), rd32(p + 22));
    if (valid & 4) { setVel(a, rd16(p + 26), rd16(p + 28)); a.vrate = (int16_t)rd16(p + 30); }
    if (valid & 8) a.squawk = rd16(p + 32);
    a.emerg = p[34]; a.rssi = (int16_t)rd16(p + 43);
    xSemaphoreGive(dataMux);
  }
}
static void adsbStep() {
  static uint8_t buf[512], dec[512]; static size_t idx = 0;
  int guard = 0;
  while (SerialADSB.available() && guard++ < 2048) {
    uint8_t b = SerialADSB.read();
    if (b == 0) {
      if (idx > 0) { size_t n = cobsDecode(buf, idx, dec); if (n > 0) adsbProcess(dec, n); idx = 0; }
    } else { if (idx < sizeof(buf)) buf[idx++] = b; else idx = 0; }
  }
}

// ============================================================================
// IO TASK: power MCU, battery
// ============================================================================
static void powerLine(char *l) {
  if (!strncmp(l, "ST:", 3)) {
    int p, u, o, r, c;
    if (sscanf(l, "ST:P%d,U%d,O%d,R%d,C%d", &p, &u, &o, &r, &c) == 5) {
      BtnMsg m; m.mask = (p ? 1 : 0) | (u ? 2 : 0) | (o ? 4 : 0) | (r ? 8 : 0);
      xQueueSend(btnQ, &m, 0);
      xSemaphoreTake(dataMux, portMAX_DELAY); S.charge = c; S.powerOk = true; xSemaphoreGive(dataMux);
    }
  } else if (!strncmp(l, "EVT:SHUTDOWN", 12)) shutdownReq = true;
}
static void powerStep() {
  static char line[64]; static int n = 0; int guard = 0;
  while (SerialPower.available() && guard++ < 256) {
    char c = SerialPower.read();
    if (c == '\n' || c == '\r') { if (n) { line[n] = 0; powerLine(line); n = 0; } }
    else if (n < 63) line[n++] = c;
  }
}
static const struct { uint16_t mv; uint8_t pct; } BT[] = {{3000, 0}, {3200, 5}, {3500, 20}, {3610, 40}, {3700, 60}, {3830, 80}, {4100, 95}, {4200, 100}};
static uint8_t batPercent(float mv) {
  if (mv <= BT[0].mv) return 0;
  for (int i = 1; i < 8; i++) if (mv <= BT[i].mv) {
    float t = (mv - BT[i - 1].mv) / (float)(BT[i].mv - BT[i - 1].mv);
    return (uint8_t)lroundf(BT[i - 1].pct + t * (BT[i].pct - BT[i - 1].pct));
  }
  return 100;
}
static float batFilt = 0;
static void batStep() {
  uint32_t acc = 0; for (int i = 0; i < 8; i++) acc += analogReadMilliVolts(BAT_PIN);
  float mv = (acc / 8.0f) * BAT_DIV;
  batFilt = (batFilt < 1) ? mv : batFilt * 0.92f + mv * 0.08f;
}

// ============================================================================
// IO TASK: IMU / compass / calibration
// ============================================================================
static float q0 = 1, q1 = 0, q2 = 0, q3 = 0;
static void mahony(float gx, float gy, float gz, float ax, float ay, float az, float dt, float kp) {
  float an = sqrtf(ax * ax + ay * ay + az * az);
  if (an > 0.6f && an < 1.6f) {
    ax /= an; ay /= an; az /= an;
    float vx = 2 * (q1 * q3 - q0 * q2), vy = 2 * (q0 * q1 + q2 * q3), vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
    gx += kp * (ay * vz - az * vy); gy += kp * (az * vx - ax * vz); gz += kp * (ax * vy - ay * vx);
  }
  gx *= 0.5f * dt; gy *= 0.5f * dt; gz *= 0.5f * dt;
  float qa = q0, qb = q1, qc = q2;
  q0 += (-qb * gx - qc * gy - q3 * gz);
  q1 += (qa * gx + qc * gz - q3 * gy);
  q2 += (qa * gy - qb * gz + q3 * gx);
  q3 += (qa * gz + qb * gy - qc * gx);
  float n = 1.0f / sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  q0 *= n; q1 *= n; q2 *= n; q3 *= n;
}
static float upV[3] = {0, 0, 1}, magFilt[3] = {0, 0, 0}, magDev[3] = {0, 0, 0}, gMagV = 1, accDev[3], gyrDev[3];
static uint8_t orientCur = 0, orientCand = 0; static uint32_t orientT = 0;

static uint8_t calMode = 0, calStep = 0, calState = CAL_IDLE, calProg = 0;
static char calMsg[44] = "";
static uint32_t calEndMs = 0, calStartMs = 0;
static float calPos[6][3]; static int calAxis[6], calSign[6]; static float calGyroSum[3]; static int calGyroN = 0;
static float cwMin[3], cwMax[3], cwSum[3], cwGMin[3], cwGMax[3], cwGSum[3]; static int cwN = 0;
static float magMin[3], magMax[3], magSpanV[3] = {0, 0, 0};
#define CAL_WIN 30

static void calSetMsg(const char *m) { strncpy(calMsg, m, sizeof(calMsg) - 1); calMsg[sizeof(calMsg) - 1] = 0; }
static void calWindowReset() { cwN = 0; for (int i = 0; i < 3; i++) { cwMin[i] = 1e9; cwMax[i] = -1e9; cwSum[i] = 0; cwGMin[i] = 1e9; cwGMax[i] = -1e9; cwGSum[i] = 0; } }
static void calFinish(bool ok, const char *m) { calState = ok ? CAL_DONE : CAL_FAIL; calSetMsg(m); calEndMs = millis(); if (ok) calProg = 100; Serial.println(m); }
static void calStartAccel() {
  calMode = 1; calStep = 0; calState = CAL_COLLECT; calProg = 0; calGyroN = 0; for (int i = 0; i < 3; i++) calGyroSum[i] = 0;
  calWindowReset(); calSetMsg(ACC_PROMPT[0]);
  Serial.printf("[CAL] IMU 1/6: %s (auto-detects, no button needed)\n", ACC_PROMPT[0]);
}
static void calStartMag() {
  calMode = 2; calStep = 0; calState = CAL_WAIT; calProg = 0;
  for (int i = 0; i < 3; i++) { magMin[i] = 1e9; magMax[i] = -1e9; magSpanV[i] = 0; }
  calSetMsg("Press OK, then rotate in all directions"); Serial.println("[CAL] MAG: send 'cal ok' then rotate the device in all directions.");
}
static bool accelSolve() {
  int axis[3], sg[3];
  const int pairA[3] = {4, 2, 0}, pairB[3] = {5, 3, 1};   // device X, Y, Z
  for (int d = 0; d < 3; d++) {
    int a = pairA[d], b = pairB[d];
    axis[d] = calAxis[a]; sg[d] = calSign[a];
    if (calAxis[a] != calAxis[b]) return false;
  }
  if (axis[0] == axis[1] || axis[0] == axis[2] || axis[1] == axis[2]) return false;
  for (int d = 0; d < 3; d++) {
    int i = axis[d]; float a = calPos[pairA[d]][i], b = calPos[pairB[d]][i];
    float span = fabsf(a - b); if (span < 1.2f) return false;
    cfg.accBias[i] = (a + b) / 2.0f; cfg.accScale[i] = 2.0f / span;
    cfg.axMap[d] = i; cfg.axSgn[d] = sg[d];
  }
  for (int i = 0; i < 3; i++) cfg.gyroBias[i] = calGyroN ? calGyroSum[i] / calGyroN : 0;
  cfg.accOk = 1; return true;
}
static void calAccelSample(const float *a, const float *g) {
  if (calMode != 1 || calState != CAL_COLLECT) return;
  for (int i = 0; i < 3; i++) {
    cwMin[i] = min(cwMin[i], a[i]); cwMax[i] = max(cwMax[i], a[i]); cwSum[i] += a[i];
    cwGMin[i] = min(cwGMin[i], g[i]); cwGMax[i] = max(cwGMax[i], g[i]); cwGSum[i] += g[i];
  }
  cwN++;
  calProg = (uint8_t)((calStep * 100 + cwN * 100 / CAL_WIN) / 6);
  if (cwN < CAL_WIN) return;
  bool still = true;
  for (int i = 0; i < 3; i++) if (cwMax[i] - cwMin[i] > 0.35f) still = false;   // tolerant: slight wobble is fine
  float avg[3]; for (int i = 0; i < 3; i++) avg[i] = cwSum[i] / cwN;
  int ai = 0; for (int i = 1; i < 3; i++) if (fabsf(avg[i]) > fabsf(avg[ai])) ai = i;
  int sgn = avg[ai] > 0 ? 1 : -1;
  float mag = sqrtf(avg[0] * avg[0] + avg[1] * avg[1] + avg[2] * avg[2]);
  bool ok = still && fabsf(avg[ai]) > 0.75f && mag > 0.8f && mag < 1.25f;
  if (ok) {
    int s = calStep;
    switch (s) {
      case 1: ok = (ai == calAxis[0] && sgn != calSign[0]); break;
      case 2: ok = (ai != calAxis[0]); break;
      case 3: ok = (ai == calAxis[2] && sgn != calSign[2]); break;
      case 4: ok = (ai != calAxis[0] && ai != calAxis[2]); break;
      case 5: ok = (ai == calAxis[4] && sgn != calSign[4]); break;
      default: break;
    }
  }
  if (!ok) { calWindowReset(); return; }
  for (int i = 0; i < 3; i++) calPos[calStep][i] = avg[i];
  calAxis[calStep] = ai; calSign[calStep] = sgn;
  bool gStill = true; for (int i = 0; i < 3; i++) if (cwGMax[i] - cwGMin[i] > 25.0f) gStill = false;
  if (gStill) { for (int i = 0; i < 3; i++) calGyroSum[i] += cwGSum[i] / cwN; calGyroN++; }
  calStep++; calWindowReset();
  if (calStep >= 6) {
    if (accelSolve()) { saveReq = true; calFinish(true, "IMU calibration saved"); }
    else calFinish(false, "IMU cal failed: axes unclear, retry");
  } else {
    calSetMsg(ACC_PROMPT[calStep]);
    Serial.printf("[CAL] IMU %d/6: %s\n", calStep + 1, ACC_PROMPT[calStep]);
  }
}
static bool magSpansOk() { for (int i = 0; i < 3; i++) if (magSpanV[i] < 0.35f) return false; return true; }
static void magCalSolve() {
  float avg = (magSpanV[0] + magSpanV[1] + magSpanV[2]) / 3.0f;
  for (int i = 0; i < 3; i++) { cfg.magOff[i] = (magMax[i] + magMin[i]) / 2.0f; cfg.magScale[i] = avg / max(0.05f, magSpanV[i]); }
  cfg.magOk = 1; saveReq = true; calFinish(true, "Compass calibration saved");
}
static void calMagSample(const float *g) {
  if (calMode != 2 || calState != CAL_COLLECT) return;
  for (int i = 0; i < 3; i++) { magMin[i] = min(magMin[i], g[i]); magMax[i] = max(magMax[i], g[i]); magSpanV[i] = magMax[i] - magMin[i]; }
  uint32_t t = millis() - calStartMs;
  float cov = (magSpanV[0] + magSpanV[1] + magSpanV[2]) / (3 * 0.6f);
  calProg = (uint8_t)clampf(min(t / 250.0f, cov * 100.0f), 0, 99);
  if (t > 20000 && magSpansOk()) magCalSolve();
  else if (t > 70000) calFinish(false, "Compass cal failed: too little motion");
}
static void calCommands() {
  uint8_t c = calCmd; if (!c) return; calCmd = 0;
  if (c == 1) calStartAccel();
  else if (c == 2) calStartMag();
  else if (c == 3) {
    if (calMode == 2 && calState == CAL_WAIT) { calState = CAL_COLLECT; calStartMs = millis(); calSetMsg("Rotate through all directions"); }
    else if (calMode == 2 && calState == CAL_COLLECT) { if (magSpansOk()) magCalSolve(); else calSetMsg("Keep rotating, not enough coverage"); }
  } else if (c == 4) { calMode = 0; calState = CAL_IDLE; calMsg[0] = 0; Serial.println("[CAL] cancelled"); }
  else if (c == 5) {
    for (int i = 0; i < 3; i++) { cfg.axMap[i] = i; cfg.axSgn[i] = 1; cfg.accBias[i] = 0; cfg.accScale[i] = 1; cfg.gyroBias[i] = 0; cfg.magOff[i] = 0; cfg.magScale[i] = 1; }
    cfg.accOk = 0; cfg.magOk = 0; saveReq = true; Serial.println("[CAL] calibration reset");
  }
}
static void imuStep() {
  static uint32_t lastUs = micros();
  if (!imuOk) return;
  imu.getSensorData();
  float ra[3] = {imu.data.accelX, imu.data.accelY, imu.data.accelZ};
  float rg[3] = {imu.data.gyroX, imu.data.gyroY, imu.data.gyroZ};
  calAccelSample(ra, rg);
  for (int d = 0; d < 3; d++) {
    int s = cfg.axMap[d];
    accDev[d] = cfg.axSgn[d] * (ra[s] - cfg.accBias[s]) * cfg.accScale[s];
    gyrDev[d] = cfg.axSgn[d] * (rg[s] - cfg.gyroBias[s]);
  }
  uint32_t nu = micros(); float dt = clampf((nu - lastUs) * 1e-6f, 0.001f, 0.05f); lastUs = nu;
  mahony(gyrDev[0] * DEG2RAD, gyrDev[1] * DEG2RAD, gyrDev[2] * DEG2RAD, accDev[0], accDev[1], accDev[2], dt, millis() < 3000 ? 10.0f : 2.5f);
  upV[0] = 2 * (q1 * q3 - q0 * q2); upV[1] = 2 * (q0 * q1 + q2 * q3); upV[2] = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
  gMagV = sqrtf(accDev[0] * accDev[0] + accDev[1] * accDev[1] + accDev[2] * accDev[2]);
  if (fabsf(upV[2]) < 0.8f) {
    float ax = fabsf(upV[0]), ay = fabsf(upV[1]);
    if (fabsf(ax - ay) > 0.2f) {
      uint8_t oc = (ay > ax) ? (upV[1] > 0 ? 0 : 2) : (upV[0] > 0 ? 1 : 3);
      if (oc == orientCur) orientT = millis();
      else if (oc != orientCand) { orientCand = oc; orientT = millis(); }
      else if (millis() - orientT > 450) orientCur = oc;
    }
  }
}
static void magStep() {
  if (!magOk) return;
  float raw[3] = {((float)mag.getMeasurementX() - 131072.0f) / 16384.0f, ((float)mag.getMeasurementY() - 131072.0f) / 16384.0f, ((float)mag.getMeasurementZ() - 131072.0f) / 16384.0f};
  calMagSample(raw);
  float m[3];
  for (int i = 0; i < 3; i++) m[i] = (raw[i] - cfg.magOff[i]) * cfg.magScale[i];
  for (int d = 0; d < 3; d++) magDev[d] = MAG_SGN[d] * m[MAG_SRC[d]];
  for (int i = 0; i < 3; i++) magFilt[i] = magFilt[i] * 0.7f + magDev[i] * 0.3f;
}

// ============================================================================
// IO TASK: GNSS + main loop
// ============================================================================
static void gnssStep(uint32_t now) {
  int guard = 0;
  while (SerialGNSS.available() && guard++ < 512) gps.encode(SerialGNSS.read());
  for (int i = 0; i < 6; i++) if (gsvs[i]->isUpdated()) { gsvVal[i] = atoi(gsvs[i]->value()); gsvT[i] = now; }
  static uint32_t tPub = 0, tSaved = 0; static double sLat = 0, sLon = 0;
  if (now - tPub < 100) return; tPub = now;
  int view = 0; for (int i = 0; i < 6; i++) if (gsvT[i] && now - gsvT[i] < 5000) view += gsvVal[i];
  bool fix = gps.location.isValid() && gps.location.age() < 3000;
  xSemaphoreTake(dataMux, portMAX_DELAY);
  S.fix = fix; S.satsUsed = gps.satellites.isValid() ? gps.satellites.value() : 0; S.satsView = view;
  if (fix) {
    S.lat = gps.location.lat(); S.lon = gps.location.lng();
    S.hasLast = true; S.lastLat = S.lat; S.lastLon = S.lon;
    cfg.hasLast = 1; cfg.lastLat = S.lat; cfg.lastLon = S.lon;
  }
  S.altM = gps.altitude.isValid() ? gps.altitude.meters() : 0; S.spdKt = gps.speed.isValid() ? gps.speed.knots() : 0;
  S.course = gps.course.isValid() ? gps.course.deg() : 0; S.hdop = gps.hdop.isValid() ? gps.hdop.hdop() : 99;
  if (gps.time.isValid() && gps.date.isValid() && gps.date.year() > 2020) {
    S.timeValid = true;
    S.localEpoch = civilToEpoch(gps.date.year(), gps.date.month(), gps.date.day(), gps.time.hour(), gps.time.minute(), gps.time.second()) + TZ_OFFSET_SEC;
    S.epochMs = now - gps.time.age();
  }
  xSemaphoreGive(dataMux);
  if (fix && now - tSaved > 60000) {
    double d = TinyGPSPlus::distanceBetween(sLat, sLon, S.lat, S.lon);
    if (d > 1000 || tSaved == 0) { sLat = S.lat; sLon = S.lon; tSaved = now; saveReq = true; }
  }
}
static void ioTask(void *) {
  uint32_t tImu = 0, tMag = 0, tBat = 0, tHouse = 0, tPub = 0, tStat = 0, tCfg = 0, tRate = 0, lastRatePk = 0;
  for (;;) {
    uint32_t now = millis();
    gnssStep(now); adsbStep(); powerStep(); calCommands();
    if (now - tImu >= 10) { tImu = now; imuStep(); }
    if (now - tMag >= 20) { tMag = now; magStep(); }
    if (now - tBat >= 50) { tBat = now; batStep(); }
    if (now - tStat >= 3000) { tStat = now; sendPower("CMD:STATUS\n"); }
    if (now - tCfg >= 4000) { tCfg = now; if (!(millis() - adsbLastPkt < 4000)) adsbConfigure(); }
    if (now - tRate >= 1000) { tRate = now; S.adsbRate = adsbPkts - lastRatePk; lastRatePk = adsbPkts; }
    if (now - tHouse >= 500) {
      tHouse = now;
      xSemaphoreTake(dataMux, portMAX_DELAY);
      int n = 0;
      for (int i = 0; i < MAX_AC; i++) if (S.ac[i].active) {
        Aircraft &a = S.ac[i];
        if (a.has & 1) { if (now - a.posMs > PRED_MAX_MS) a.active = false; else n++; }
        else if (now - a.lastSeen > 20000) a.active = false;
      }
      S.nTracked = n; S.adsbOk = (now - adsbLastPkt) < 3000 && adsbPkts > 0;
      xSemaphoreGive(dataMux);
    }
    if (calMode && (calState == CAL_DONE || calState == CAL_FAIL) && now - calEndMs > 3000) { calMode = 0; calState = CAL_IDLE; calMsg[0] = 0; }
    if (now - tPub >= 20) {
      tPub = now;
      float pct = batPercent(batFilt);
      xSemaphoreTake(dataMux, portMAX_DELAY);
      S.batMv = (uint16_t)batFilt; S.batPct = (S.charge == 2) ? 100 : (uint8_t)pct;
      S.gMag = gMagV; S.orientAuto = orientCur;
      for (int i = 0; i < 3; i++) { S.up[i] = upV[i]; S.mf[i] = magFilt[i]; S.acc[i] = accDev[i]; S.gyr[i] = gyrDev[i]; S.mag[i] = magDev[i]; S.magSpan[i] = magSpanV[i]; }
      S.imuOk = imuOk; S.magOk = magOk;
      S.calMode = calMode; S.calStep = calStep; S.calState = calState; S.calProgress = calProg; memcpy(S.calMsg, calMsg, sizeof(calMsg));
      xSemaphoreGive(dataMux);
    }
    vTaskDelay(1);
  }
}

// ============================================================================
// MAP TILE CACHE + ASSET LOADER (PSRAM)
// ============================================================================
static bool tileOut(int16_t x, int16_t y, uint16_t w, uint16_t h, uint16_t *bmp) {
  if (!decodeDst) return 0;
  for (int r = 0; r < h; r++) {
    int yy = y + r; if (yy < 0 || yy >= decodeH || x < 0 || x >= decodeW) continue;
    int cw = min((int)w, decodeW - x);
    memcpy(&decodeDst[yy * decodeW + x], &bmp[r * w], cw * 2);
  }
  return 1;
}
static bool isMissing(int z, int set, int32_t x, int32_t y) {
  bool f = false;
  portENTER_CRITICAL(&tileSpin);
  for (int i = 0; i < missN; i++) if (missKeys[i].z == z && missKeys[i].set == set && missKeys[i].x == x && missKeys[i].y == y) { f = true; break; }
  portEXIT_CRITICAL(&tileSpin);
  return f;
}
static void addMissing(int z, int set, int32_t x, int32_t y) {
  portENTER_CRITICAL(&tileSpin);
  missKeys[missHead].z = z; missKeys[missHead].set = set; missKeys[missHead].x = x; missKeys[missHead].y = y;
  missHead = (missHead + 1) % 160; if (missN < 160) missN++;
  portEXIT_CRITICAL(&tileSpin);
  tileMisses++;
}
static TileSlot *findTile(int z, int set, int32_t x, int32_t y, bool readyOnly) {
  for (int i = 0; i < nSlots; i++) {
    TileSlot &t = tiles[i];
    if (t.state != TS_FREE && t.z == z && t.set == set && t.x == x && t.y == y && (!readyOnly || t.state == TS_READY)) return &t;
  }
  return NULL;
}
static bool jpegSize(const char *path, uint16_t &w, uint16_t &h) {
  File f = SD_MMC.open(path); if (!f) return false;
  uint8_t b[5];
  if (f.read(b, 2) != 2 || b[0] != 0xFF || b[1] != 0xD8) { f.close(); return false; }
  while (f.available()) {
    int c = f.read(); if (c != 0xFF) continue;
    int m; do { m = f.read(); } while (m == 0xFF);
    if (m < 0) break;
    if (m == 0xD8 || m == 0x01 || (m >= 0xD0 && m <= 0xD7)) continue;
    if (f.read(b, 2) != 2) break;
    int len = (b[0] << 8) | b[1];
    if (m >= 0xC0 && m <= 0xCF && m != 0xC4 && m != 0xC8 && m != 0xCC) {
      if (f.read(b, 5) != 5) break;
      h = (b[1] << 8) | b[2]; w = (b[3] << 8) | b[4]; f.close(); return true;
    }
    f.seek(f.position() + len - 2);
  }
  f.close(); return false;
}
static bool decodeAsset(Asset &a, const char *path) {
  if (!SD_MMC.exists(path)) return false;
  uint16_t w, h; if (!jpegSize(path, w, h)) return false;
  int sc = 1; while ((w / sc > a.stride || h / sc > a.maxh) && sc < 8) sc *= 2;
  TJpgDec.setJpgScale(sc);
  decodeDst = a.px; decodeW = a.stride; decodeH = a.maxh;
  memset(a.px, 0, a.stride * a.maxh * 2);
  uint16_t r = TJpgDec.drawFsJpg(0, 0, path, SD_MMC);
  decodeDst = NULL; decodeW = decodeH = tileW; TJpgDec.setJpgScale(tShift ? 2 : 1);
  a.w = min((int)((w + sc - 1) / sc), a.stride); a.h = min((int)((h + sc - 1) / sc), a.maxh);
  return r == 0;
}
static void assetService(Asset &a, const char *want, const char *dir, bool upper) {
  if (!want[0] || !a.px || !strcmp(a.key, want)) return;
  char path[48], k[8]; strncpy(k, want, 7); k[7] = 0;
  a.state = 1; strncpy(a.key, k, 7); a.key[7] = 0;
  bool ok = false;
  for (int pass = 0; pass < 2 && !ok; pass++) {
    char nm[8]; strncpy(nm, k, 7); nm[7] = 0;
    bool up = (pass == 0) ? upper : !upper;
    for (char *c = nm; *c; c++) *c = up ? toupper(*c) : tolower(*c);
    snprintf(path, sizeof(path), "%s/%s.jpg", dir, nm);
    ok = decodeAsset(a, path);
  }
  a.state = ok ? 2 : 3;
}
static void tileTask(void *) {
  char path[48];
  for (;;) {
    char wl[8], wf[8];
    portENTER_CRITICAL(&tileSpin); memcpy(wl, wantLogo, 8); memcpy(wf, wantFlag, 8); portEXIT_CRITICAL(&tileSpin);
    bool didWork = false;
    if (wl[0] && strcmp(wl, logoA.key)) { assetService(logoA, wl, AIRLINE_DIR, true); didWork = true; }
    else if (wf[0] && strcmp(wf, flagA.key)) { assetService(flagA, wf, FLAG_DIR, false); didWork = true; }
    if (!didWork) {
      TileKey w[24]; int n;
      portENTER_CRITICAL(&tileSpin); n = nWanted; memcpy(w, wanted, sizeof(TileKey) * n); portEXIT_CRITICAL(&tileSpin);
      for (int k = 0; k < n && !didWork; k++) {
        if (findTile(w[k].z, w[k].set, w[k].x, w[k].y, false) || isMissing(w[k].z, w[k].set, w[k].x, w[k].y)) continue;
        int slot = -1; uint32_t oldest = 0xFFFFFFFF;
        for (int i = 0; i < nSlots; i++) {
          if (tiles[i].state == TS_FREE) { slot = i; break; }
          if (tiles[i].state == TS_READY && millis() - tiles[i].used > 500 && tiles[i].used < oldest) { oldest = tiles[i].used; slot = i; }
        }
        if (slot < 0) break;
        TileSlot &t = tiles[slot];
        t.state = TS_LOADING; t.z = w[k].z; t.set = w[k].set; t.x = w[k].x; t.y = w[k].y;
        snprintf(path, sizeof(path), "/%s/%d/%d/%d.jpg", mapDirs[t.set], (int)t.z, (int)t.x, (int)t.y);
        didWork = true;
        if (!SD_MMC.exists(path)) { addMissing(t.z, t.set, t.x, t.y); t.state = TS_FREE; continue; }
        decodeDst = t.px; decodeW = decodeH = tileW;
        uint16_t r = TJpgDec.drawFsJpg(0, 0, path, SD_MMC);
        decodeDst = NULL;
        if (r != 0) { addMissing(t.z, t.set, t.x, t.y); t.state = TS_FREE; }
        else { t.used = millis(); t.state = TS_READY; tileLoads++; }
      }
    }
    vTaskDelay(didWork ? 1 : 12);
  }
}
static void scanSetZoom(int idx) {
  int mn = 99, mx = -1; char p[32]; snprintf(p, sizeof(p), "/%s", mapDirs[idx]);
  File root = SD_MMC.open(p);
  if (root && root.isDirectory()) {
    File f = root.openNextFile();
    while (f) {
      if (f.isDirectory()) {
        const char *nm = f.name(); const char *sl = strrchr(nm, '/'); if (sl) nm = sl + 1;
        if (nm[0] >= '0' && nm[0] <= '9') { int z = atoi(nm); mn = min(mn, z); mx = max(mx, z); }
      }
      f.close(); f = root.openNextFile();
    }
  }
  zMinSet[idx] = (mx >= 0) ? mn : 0; zMaxSet[idx] = (mx >= 0) ? mx : 0; setOk[idx] = (mx >= 0);
}
static void scanMapSets() {
  nMapSets = 0;
  File root = SD_MMC.open("/");
  if (root && root.isDirectory()) {
    File f = root.openNextFile();
    while (f && nMapSets < 8) {
      if (f.isDirectory()) {
        const char *nm = f.name(); const char *sl = strrchr(nm, '/'); if (sl) nm = sl + 1;
        if (!strncasecmp(nm, "maps", 4) && strlen(nm) < 20) { strcpy(mapDirs[nMapSets], nm); nMapSets++; }
      }
      f.close(); f = root.openNextFile();
    }
  }
  for (int i = 1; i < nMapSets; i++) if (!strcmp(mapDirs[i], "maps")) { char t[20]; strcpy(t, mapDirs[0]); strcpy(mapDirs[0], mapDirs[i]); strcpy(mapDirs[i], t); }
  for (int i = 0; i < nMapSets; i++) scanSetZoom(i);
}
static void selectMapSet(int idx) {
  if (nMapSets == 0) { mapOk = false; return; }
  curSet = ((idx % nMapSets) + nMapSets) % nMapSets;
  zMinAvail = zMinSet[curSet]; zMaxAvail = zMaxSet[curSet]; mapOk = setOk[curSet];
  strncpy(cfg.mapSet, mapDirs[curSet], 19); cfg.mapSet[19] = 0;
  mzoomT = clampf(mzoomT, (float)zMinAvail, (float)zMaxAvail + 0.9f);
}
static bool tilesInit() {
  size_t freeP = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
  if (freeP < 700 * 1024) return false;
  int slots; size_t each;
  if (freeP >= 2300 * 1024) { tShift = 0; tileW = 256; each = 131072; slots = (int)min((size_t)16, (freeP - 700 * 1024) / each); }
  else { tShift = 1; tileW = 128; each = 32768; slots = (int)min((size_t)24, (freeP - 450 * 1024) / each); }
  for (int i = 0; i < slots && i < TILE_MAX_SLOTS; i++) {
    tiles[i].px = (uint16_t *)heap_caps_malloc(each, MALLOC_CAP_SPIRAM);
    if (!tiles[i].px) break;
    tiles[i].state = TS_FREE; nSlots++;
  }
  logoA.px = (uint16_t *)heap_caps_malloc(logoA.stride * logoA.maxh * 2, MALLOC_CAP_SPIRAM);
  flagA.px = (uint16_t *)heap_caps_malloc(flagA.stride * flagA.maxh * 2, MALLOC_CAP_SPIRAM);
  return nSlots >= 8;
}

// ============================================================================
// DISPLAY
// ============================================================================
static void flushTask(void *) {
  for (;;) { xSemaphoreTake(flushReq, portMAX_DELAY); pendingCv->flush(); xSemaphoreGive(flushDone); vTaskDelay(1); }
}
static void applyBrightness() { float b = cfg.bright / 100.0f; analogWrite(TFT_LED, (int)(b * b * 255.0f + 0.5f)); }
static void applyOrientation(int o) {
  orient = o & 3; int rot = (orient + cfg.rotOffset) & 3;
  xSemaphoreTake(flushDone, portMAX_DELAY);
  tft->setRotation(rot); SW = tft->width(); SH = tft->height();
  for (int b = 0; b < 2; b++) { delete cvs[b]; cvs[b] = new FBCanvas(SW, SH, fbs[b], tft); cvs[b]->setTextWrap(false); }
  xSemaphoreGive(flushDone);
  G = cvs[curBuf]; FB = fbs[curBuf];
}
static void present() {
  xSemaphoreTake(flushDone, portMAX_DELAY);
  pendingCv = G; xSemaphoreGive(flushReq);
  curBuf ^= 1; G = cvs[curBuf]; FB = fbs[curBuf];
}
static bool initDisplay() {
  bus = new Arduino_ESP32SPI(TFT_DC, TFT_CS, TFT_SCK, TFT_MOSI, TFT_MISO);
  tft = new Arduino_ST7789(bus, TFT_RST, 0, TFT_IPS_MODE, 240, 320);
  if (!tft->begin(TFT_SPI_HZ)) return false;
  for (int b = 0; b < 2; b++) {
    fbs[b] = (uint16_t *)heap_caps_malloc(240 * 320 * 2, MALLOC_CAP_SPIRAM);
    if (!fbs[b]) fbs[b] = (uint16_t *)malloc(240 * 320 * 2);
    if (!fbs[b]) return false;
    memset(fbs[b], 0, 240 * 320 * 2);
  }
  return true;
}

// ============================================================================
// DRAW HELPERS
// ============================================================================
static void txt(int x, int y, const char *s, uint16_t c, uint8_t sz) { G->setTextSize(sz); G->setTextColor(c); G->setCursor(x, y); G->print(s); }
static void txt(int x, int y, const char *s, uint16_t c) { txt(x, y, s, c, (uint8_t)1); }
static int tw(const char *s, uint8_t sz) { return strlen(s) * 6 * sz; }
static int tw(const char *s) { return strlen(s) * 6; }
static void txtC(int cx, int y, const char *s, uint16_t c, uint8_t sz) { txt(cx - tw(s, sz) / 2, y, s, c, sz); }
static void txtC(int cx, int y, const char *s, uint16_t c) { txtC(cx, y, s, c, (uint8_t)1); }
static void txtR(int rx, int y, const char *s, uint16_t c, uint8_t sz) { txt(rx - tw(s, sz), y, s, c, sz); }
static void txtR(int rx, int y, const char *s, uint16_t c) { txtR(rx, y, s, c, (uint8_t)1); }
static void txtO(int x, int y, const char *s, uint16_t c) {
  txt(x - 1, y, s, C_BLACK); txt(x + 1, y, s, C_BLACK); txt(x, y - 1, s, C_BLACK); txt(x, y + 1, s, C_BLACK); txt(x, y, s, c);
}
static void shadeRect(int x, int y, int w, int h, uint8_t mode) {
  if (x < 0) { w += x; x = 0; } if (y < 0) { h += y; y = 0; }
  if (x + w > SW) w = SW - x; if (y + h > SH) h = SH - y;
  if (w <= 0 || h <= 0) return;
  for (int j = 0; j < h; j++) {
    uint16_t *p = FB + (y + j) * SW + x;
    if (mode == 1) for (int i = 0; i < w; i++) { *p = (*p >> 1) & 0x7BEF; p++; }
    else for (int i = 0; i < w; i++) { *p = (*p >> 2) & 0x39E7; p++; }
  }
}
static void drawArrow(int cx, int cy, int dir, uint16_t c) {
  switch (dir) {
    case 0: G->fillTriangle(cx, cy - 4, cx - 4, cy + 3, cx + 4, cy + 3, c); break;
    case 1: G->fillTriangle(cx + 4, cy, cx - 3, cy - 4, cx - 3, cy + 4, c); break;
    case 2: G->fillTriangle(cx, cy + 4, cx - 4, cy - 3, cx + 4, cy - 3, c); break;
    default: G->fillTriangle(cx - 4, cy, cx + 3, cy - 4, cx + 3, cy + 4, c); break;
  }
}
static const int8_t PLANE_PT[16][2] = {{0, -9}, {2, -3}, {8, 2}, {8, 4}, {2, 2}, {1, 7}, {4, 9}, {4, 10}, {0, 9}, {-4, 10}, {-4, 9}, {-1, 7}, {-2, 2}, {-8, 4}, {-8, 2}, {-2, -3}};
static void drawPlane(int cx, int cy, float hdg, float sc, uint16_t fill, uint16_t outline) {
  float a = hdg * DEG2RAD, sa = sinf(a), ca = cosf(a);
  int px[16], py[16];
  for (int i = 0; i < 16; i++) {
    float x = PLANE_PT[i][0] * sc, y = PLANE_PT[i][1] * sc;
    px[i] = cx + (int)lroundf(x * ca - y * sa); py[i] = cy + (int)lroundf(x * sa + y * ca);
  }
  int mx = cx + (int)lroundf(-1.0f * sc * sa), my = cy + (int)lroundf(1.0f * sc * ca);
  for (int i = 0; i < 16; i++) { int j = (i + 1) & 15; G->fillTriangle(mx, my, px[i], py[i], px[j], py[j], fill); }
  for (int i = 0; i < 16; i++) { int j = (i + 1) & 15; G->drawLine(px[i], py[i], px[j], py[j], outline); }
}
static void drawOwnship(int cx, int cy, float hdg, uint16_t fill, bool hollow) {
  float a = hdg * DEG2RAD, sa = sinf(a), ca = cosf(a);
  const int8_t P[4][2] = {{0, -11}, {8, 9}, {0, 5}, {-8, 9}};
  int px[4], py[4];
  for (int i = 0; i < 4; i++) { px[i] = cx + (int)lroundf(P[i][0] * ca - P[i][1] * sa); py[i] = cy + (int)lroundf(P[i][0] * sa + P[i][1] * ca); }
  if (!hollow) { G->fillTriangle(px[0], py[0], px[1], py[1], px[2], py[2], fill); G->fillTriangle(px[0], py[0], px[2], py[2], px[3], py[3], fill); }
  for (int i = 0; i < 4; i++) { int j = (i + 1) & 3; G->drawLine(px[i], py[i], px[j], py[j], C_WHITE); }
  G->drawCircle(cx, cy, 12, hollow ? C_YELLOW : C_WHITE);
}
static void dottedCircle(int cx, int cy, int r, uint16_t c, uint32_t now) {
  int ph = (now / 50) % 30;
  for (int i = 0; i < 12; i++) { float a = (i * 30 + ph) * DEG2RAD; G->fillRect(cx + (int)lroundf(sinf(a) * r) - 1, cy - (int)lroundf(cosf(a) * r) - 1, 2, 2, c); }
}
static void blitFit(const uint16_t *px, int w, int h, int stride, int bx, int by, int bw, int bh) {
  if (!px || w <= 0 || h <= 0) return;
  float s = min((float)bw / w, (float)bh / h);
  int dw = max(1, (int)(w * s)), dh = max(1, (int)(h * s));
  int ox = bx + (bw - dw) / 2, oy = by + (bh - dh) / 2;
  for (int y = 0; y < dh; y++) {
    int yy = oy + y; if (yy < 0 || yy >= SH) continue;
    const uint16_t *src = px + (y * h / dh) * stride;
    for (int x = 0; x < dw; x++) { int xx = ox + x; if (xx >= 0 && xx < SW) FB[yy * SW + xx] = src[x * w / dw]; }
  }
}
static void fmtAlt(char *b, size_t n, int ft) {
  if (cfg.units == 0) { if (ft >= 18000) snprintf(b, n, "FL%03d", ft / 100); else snprintf(b, n, "%dft", ft); }
  else snprintf(b, n, "%dm", (int)(ft * 0.3048f));
}
static void fmtDist(char *b, size_t n, float m) {
  if (cfg.units == 0) { float nm = m / 1852.0f; if (nm < 10) snprintf(b, n, "%.1fnm", nm); else snprintf(b, n, "%.0fnm", nm); }
  else { float km = m / 1000.0f; if (km < 10) snprintf(b, n, "%.1fkm", km); else snprintf(b, n, "%.0fkm", km); }
}
static void fmtSpd(char *b, size_t n, float kt) { if (cfg.units == 0) snprintf(b, n, "%dkt", (int)kt); else snprintf(b, n, "%dkmh", (int)(kt * 1.852f)); }
static void degMark(int x, int y, uint16_t c) { G->drawCircle(x + 1, y + 1, 1, c); }
static void assetWant(const char *logo, const char *flag) {
  portENTER_CRITICAL(&tileSpin);
  strncpy(wantLogo, logo, 7); wantLogo[7] = 0; strncpy(wantFlag, flag, 7); wantFlag[7] = 0;
  portEXIT_CRITICAL(&tileSpin);
}
static void showToast(const char *s) { strncpy(toast, s, 39); toast[39] = 0; toastUntil = millis() + 2200; }

// ============================================================================
// MODES / SETTINGS
// ============================================================================
static int modesFor(uint8_t pg, uint8_t *out) {
  switch (pg) {
    case P_MAP: out[0] = M_PAGE; out[1] = M_SELECT; out[2] = M_ZOOM; out[3] = M_BRIGHT; return 4;
    case P_TRAFFIC: out[0] = M_PAGE; out[1] = M_SCROLL; out[2] = M_BRIGHT; return 3;
    case P_SETTINGS: out[0] = M_PAGE; out[1] = M_ITEM; out[2] = M_VALUE; return 3;
    case P_DETAIL: out[0] = M_SCROLL; out[1] = M_BRIGHT; return 2;
    default: out[0] = M_PAGE; out[1] = M_BRIGHT; return 2;
  }
}
static int curMode() { uint8_t m[4]; int n = modesFor(page, m); return m[modeIdx % n]; }
static const char *SET_NAMES[SI_COUNT] = {"Brightness", "Orientation", "Panel rotation", "Units", "Map type", "Plane cards", "Map labels", "Track lines", "Auto zoom", "Button layout", "ADS-B bias tee", "Calibrate IMU", "Calibrate compass", "Reset calibration", "Clear last position", "Shutdown"};
static void settingValue(int i, char *b, size_t n) {
  static const char *O[] = {"AUTO", "UP", "RIGHT", "DOWN", "LEFT"};
  switch (i) {
    case SI_BRIGHT: snprintf(b, n, "%d%%", cfg.bright); break;
    case SI_ORIENT: snprintf(b, n, "%s", O[cfg.orientMode % 5]); break;
    case SI_ROTOFF: snprintf(b, n, "%d", cfg.rotOffset); break;
    case SI_UNITS: snprintf(b, n, cfg.units ? "METRIC" : "AVIATION"); break;
    case SI_MAPTYPE: snprintf(b, n, "%s", nMapSets ? mapDirs[curSet] : "none"); break;
    case SI_CARDS: snprintf(b, n, "%d", cfg.cards); break;
    case SI_LABELS: snprintf(b, n, cfg.labels ? "ON" : "OFF"); break;
    case SI_PREDICT: snprintf(b, n, cfg.predict ? "ON" : "OFF"); break;
    case SI_AUTOZOOM: snprintf(b, n, cfg.autoZoom ? "ON" : "OFF"); break;
    case SI_BTNINV: snprintf(b, n, cfg.btnInvert ? "INVERTED" : "NORMAL"); break;
    case SI_BIAS: snprintf(b, n, cfg.biasTee ? "ON" : "OFF"); break;
    case SI_CAL_IMU: snprintf(b, n, cfg.accOk ? "done - OK:redo" : "OK: start"); break;
    case SI_CAL_MAG: snprintf(b, n, cfg.magOk ? "done - OK:redo" : "OK: start"); break;
    default: snprintf(b, n, "hold OK"); break;
  }
}
static void adjustSetting(int i, int st) {
  switch (i) {
    case SI_BRIGHT: cfg.bright = clampi(cfg.bright + st * 5, 5, 100); applyBrightness(); break;
    case SI_ORIENT: cfg.orientMode = (cfg.orientMode + 5 + st) % 5; break;
    case SI_ROTOFF: cfg.rotOffset = (cfg.rotOffset + 4 + st) & 3; applyOrientation(orient); break;
    case SI_UNITS: cfg.units ^= 1; break;
    case SI_MAPTYPE: selectMapSet(curSet + st); break;
    case SI_CARDS: cfg.cards = (cfg.cards + 7 + st) % 7; break;
    case SI_LABELS: cfg.labels ^= 1; break;
    case SI_PREDICT: cfg.predict ^= 1; break;
    case SI_AUTOZOOM: cfg.autoZoom ^= 1; break;
    case SI_BTNINV: cfg.btnInvert ^= 1; break;
    case SI_BIAS: cfg.biasTee ^= 1; adsbSetCfg(8, cfg.biasTee); break;
    default: return;
  }
  markCfg();
}
static void activateSetting(int i, bool alt) {
  switch (i) {
    case SI_CAL_IMU: calCmd = 1; break;
    case SI_CAL_MAG: calCmd = 2; break;
    case SI_CAL_RESET: if (alt) { calCmd = 5; showToast("Calibration reset"); } else showToast("Hold OK to confirm"); break;
    case SI_CLR_POS: if (alt) { cfg.hasLast = 0; xSemaphoreTake(dataMux, portMAX_DELAY); S.hasLast = false; xSemaphoreGive(dataMux); markCfg(); showToast("Last position cleared"); } else showToast("Hold OK to confirm"); break;
    case SI_SHUTDOWN: if (alt) sendPower("CMD:SHUTDOWN\n"); else showToast("Hold OK to confirm"); break;
    default: adjustSetting(i, alt ? -1 : 1); break;
  }
}

// ============================================================================
// ATTITUDE / HEADING in the *screen* frame (works in any orientation)
// ============================================================================
static const float SUPV[4][3] = {{0, 1, 0}, {1, 0, 0}, {0, -1, 0}, {-1, 0, 0}};
static const float SRTV[4][3] = {{1, 0, 0}, {0, -1, 0}, {-1, 0, 0}, {0, 1, 0}};
static float dot3(const float *a, const float *b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
static void computeAttitude(const Snap &s, float dt) {
  const float *u = s.up;
  if (fabsf(u[2]) > 0.8f) gFlat = true; else if (fabsf(u[2]) < 0.6f) gFlat = false;
  const float *su = SUPV[orient & 3], *sr = SRTV[orient & 3];
  float fwd[3], bu[3];
  if (gFlat) { for (int i = 0; i < 3; i++) { fwd[i] = su[i]; bu[i] = (i == 2) ? 1.0f : 0.0f; } }
  else { fwd[0] = 0; fwd[1] = 0; fwd[2] = -1; for (int i = 0; i < 3; i++) bu[i] = su[i]; }
  gPitch = asinf(clampf(dot3(fwd, u), -1, 1)) * RAD2DEG;
  gRoll = atan2f(-dot3(sr, u), dot3(bu, u)) * RAD2DEG;
  const float *m = s.mf;
  float e[3] = {m[1] * u[2] - m[2] * u[1], m[2] * u[0] - m[0] * u[2], m[0] * u[1] - m[1] * u[0]};
  float en = sqrtf(dot3(e, e)); if (en < 1e-4f) return;
  for (int i = 0; i < 3; i++) e[i] /= en;
  float n[3] = {u[1] * e[2] - u[2] * e[1], u[2] * e[0] - u[0] * e[2], u[0] * e[1] - u[1] * e[0]};
  float h = atan2f(dot3(fwd, e), dot3(fwd, n));
  float k = 1.0f - expf(-dt * 8.0f);
  hSin += (sinf(h) - hSin) * k; hCos += (cosf(h) - hCos) * k;
  gHeading = fmodf(atan2f(hSin, hCos) * RAD2DEG + MAG_DECLINATION_DEG + 360.0f, 360.0f);
}

// ============================================================================
// DISPLAY-TIME AIRCRAFT STATE: dead reckoning (incl. turns) + smoothing
// ============================================================================
static void computeDisp(const Snap &s, uint32_t now, float dt) {
  ndac = 0; float kx = cosf((float)curRefLat * DEG2RAD) * 111320.0f;
  for (int i = 0; i < MAX_AC; i++) sm[i].seen = false;
  for (int i = 0; i < MAX_AC && ndac < MAX_AC; i++) {
    const Aircraft &a = s.ac[i];
    if (!a.active || !(a.has & 1)) continue;
    float age = (int32_t)(now - a.posMs) / 1000.0f; if (age < 0) age = 0;
    if (age > PRED_MAX_MS / 1000.0f) continue;
    double lat = a.lat / 1e7, lon = a.lon / 1e7; float hdg = a.hdg / 100.0f, alt = (float)a.alt;
    if ((a.has & 4) && a.spd >= 20) {
      float v = a.spd / 10.0f * 0.514444f;
      float turn = (now - a.hdgMs < 6000) ? a.turn : 0.0f;
      float h0 = hdg + turn * ((int32_t)(a.posMs - a.hdgMs)) / 1000.0f;
      float h0r = h0 * DEG2RAD, w = turn * DEG2RAD, E, N;
      if (fabsf(w) < 1e-4f) { E = v * age * sinf(h0r); N = v * age * cosf(h0r); }
      else { E = v / w * (cosf(h0r) - cosf(h0r + w * age)); N = v / w * (sinf(h0r + w * age) - sinf(h0r)); }
      lat += N / 111320.0; lon += E / (111320.0 * cos(lat * 0.017453292519943295));
      hdg = h0 + turn * age;
    }
    if (a.has & 2) alt += a.vrate * (age / 60.0f);
    int si = -1, fr = -1;
    for (int k = 0; k < MAX_AC; k++) { if (sm[k].icao == a.icao) si = k; else if (sm[k].icao == 0 && fr < 0) fr = k; }
    if (si < 0 && fr >= 0) { si = fr; sm[si].icao = a.icao; sm[si].lat = lat; sm[si].lon = lon; }
    if (si >= 0) {
      sm[si].seen = true;
      if (fabs(sm[si].lat - lat) > 0.3 || fabs(sm[si].lon - lon) > 0.3) { sm[si].lat = lat; sm[si].lon = lon; }
      double k = 1.0 - exp(-dt * 10.0);
      sm[si].lat += (lat - sm[si].lat) * k; sm[si].lon += (lon - sm[si].lon) * k;
      lat = sm[si].lat; lon = sm[si].lon;
    }
    DispAc &d = dac[ndac++]; d.a = a; d.lat = lat; d.lon = lon; d.alt = alt; d.hdg = fmodf(hdg + 720.0f, 360.0f);
    d.age = age; d.stale = age * 1000.0f > STALE_MS;
    float dx = (float)(lon - curRefLon) * kx, dy = (float)(lat - curRefLat) * 111320.0f; d.dist = sqrtf(dx * dx + dy * dy);
  }
  for (int i = 0; i < MAX_AC; i++) if (!sm[i].seen) sm[i].icao = 0;
  nOrd = 0;
  for (int i = 0; i < ndac; i++) { ord[nOrd].di = i; ord[nOrd].dist = dac[i].dist; nOrd++; }
  for (int a = 1; a < nOrd; a++) { Ord t = ord[a]; int b = a - 1; while (b >= 0 && ord[b].dist > t.dist) { ord[b + 1] = ord[b]; b--; } ord[b + 1] = t; }
}
static void selectPlane(int step) {
  if (nOrd == 0) { selIcao = 0; return; }
  int cur = -1; for (int i = 0; i < nOrd; i++) if (dac[ord[i].di].a.icao == selIcao) cur = i;
  int nx = (cur < 0) ? (step > 0 ? 0 : nOrd - 1) : (cur + step + nOrd) % nOrd;
  selIcao = dac[ord[nx].di].a.icao;
}

// ============================================================================
// MAP
// ============================================================================
static inline double wx0(double lon) { return (lon + 180.0) / 360.0 * 256.0; }
static inline double wy0(double lat) { double s = sin(lat * 0.017453292519943295); return (0.5 - log((1 + s) / (1 - s)) / (4 * M_PI)) * 256.0; }
static TileRef trefs[6][6];

static void renderMapTiles(double cx0, double cy0, float zoom, int mcx, int mcy) {
  int zb = clampi((int)floorf(zoom + 0.5f), zMinAvail, zMaxAvail);
  double inv = 1.0 / pow(2.0, zoom - zb);
  double lv = (double)(1 << zb);
  double cxl = cx0 * lv, cyl = cy0 * lv;
  uint32_t step = (uint32_t)(inv * 65536.0 + 0.5); if (step < 1) step = 1;
  const uint32_t LIM = 256u << 16;
  double lx0 = cxl + (0 - mcx) * inv, lx1 = cxl + (SW - 1 - mcx) * inv;
  double ly0 = cyl + (0 - mcy) * inv, ly1 = cyl + (SH - 1 - mcy) * inv;
  int tx0 = (int)floor(lx0 / 256.0), tx1 = (int)floor(lx1 / 256.0), ty0 = (int)floor(ly0 / 256.0), ty1 = (int)floor(ly1 / 256.0);
  int nx = clampi(tx1 - tx0 + 1, 1, 6), ny = clampi(ty1 - ty0 + 1, 1, 6);
  int maxT = 1 << zb; uint32_t now = millis();
  TileKey want[24]; float wd[24]; int nw = 0;
  for (int j = 0; j < ny; j++) for (int i = 0; i < nx; i++) {
    int32_t x = tx0 + i, y = ty0 + j; TileRef &r = trefs[j][i]; r.px = NULL; r.k = 0; r.subX = r.subY = 0;
    if (x < 0 || y < 0 || x >= maxT || y >= maxT) continue;
    float ddx = (x + 0.5f) * 256.0f - (float)lx0 - (SW / 2) * (float)inv, ddy = (y + 0.5f) * 256.0f - (float)ly0 - (SH / 2) * (float)inv;
    float dist = ddx * ddx + ddy * ddy;
    for (int k = 0; k < 3; k++) {
      int zz = zb - k; if (zz < zMinAvail) break;
      int32_t xx = x >> k, yy = y >> k;
      TileSlot *t = findTile(zz, curSet, xx, yy, true);
      if (t) { t->used = now; r.px = t->px; r.k = k; r.subX = (x & ((1 << k) - 1)) * 256; r.subY = (y & ((1 << k) - 1)) * 256; break; }
      bool m = isMissing(zz, curSet, xx, yy);
      if (!m && nw < 24) { want[nw].z = zz; want[nw].set = curSet; want[nw].x = xx; want[nw].y = yy; wd[nw] = dist + k * 1e6f; nw++; }
      if (!m && k > 0) break;
    }
  }
  for (int a = 1; a < nw; a++) { TileKey kk = want[a]; float dd = wd[a]; int b = a - 1; while (b >= 0 && wd[b] > dd) { want[b + 1] = want[b]; wd[b + 1] = wd[b]; b--; } want[b + 1] = kk; wd[b + 1] = dd; }
  portENTER_CRITICAL(&tileSpin); nWanted = nw; memcpy(wanted, want, sizeof(TileKey) * nw); portEXIT_CRITICAL(&tileSpin);

  int ts = tShift, tws = tileW;
  for (int sy = 0; sy < SH; sy++) {
    double ly = ly0 + sy * inv;
    int tyIdx = (int)floor(ly / 256.0);
    uint32_t v = (uint32_t)((ly - tyIdx * 256.0) * 65536.0) >> 16; if (v > 255) v = 255;
    int ry = clampi(tyIdx - ty0, 0, 5);
    uint16_t *dst = FB + sy * SW;
    uint32_t fx = (uint32_t)((lx0 - tx0 * 256.0) * 65536.0); if (fx >= LIM) fx = LIM - 1;
    int rx = 0, sx = 0;
    while (sx < SW) {
      uint32_t remain = LIM - fx; int n = (int)((remain + step - 1) / step); if (n < 1) n = 1; if (n > SW - sx) n = SW - sx;
      TileRef &r = trefs[ry][min(rx, 5)];
      if (!r.px) { for (int i = 0; i < n; i++) *dst++ = C_MAPBG; }
      else if (r.k == 0) { const uint16_t *row = r.px + (v >> ts) * tws; uint32_t f = fx; for (int i = 0; i < n; i++) { *dst++ = row[(f >> 16) >> ts]; f += step; } }
      else {
        const uint16_t *base = r.px + ((((r.subY + v) >> r.k)) >> ts) * tws; uint32_t f = fx; int k = r.k, sub = r.subX;
        for (int i = 0; i < n; i++) { *dst++ = base[(((sub + (f >> 16)) >> k)) >> ts]; f += step; }
      }
      fx += n * step; sx += n;
      if (fx >= LIM) { fx -= LIM; rx++; }
    }
  }
}

// ============================================================================
// CARDS (leaderboard animation)
// ============================================================================
#define CARD_H 31
#define CARD_W 128
static void updateCards(float dt, int maxCards, int top) {
  for (int c = 0; c < MAX_AC; c++) if (cards[c].used) cards[c].leaving = true;
  float ky = 1.0f - expf(-dt * 11.0f), kx = 1.0f - expf(-dt * 9.0f);
  int selRank = -1; for (int r = 0; r < nOrd; r++) if (dac[ord[r].di].a.icao == selIcao) selRank = r;
  bool selOut = (selRank >= maxCards && maxCards > 0);
  for (int r = 0; r < nOrd; r++) {
    const DispAc &d = dac[ord[r].di]; int ci = -1, fr = -1;
    for (int c = 0; c < MAX_AC; c++) { if (cards[c].used && cards[c].icao == d.a.icao) ci = c; if (!cards[c].used && fr < 0) fr = c; }
    bool vis; int slot;
    if (selOut) { if (r == selRank) { vis = true; slot = maxCards - 1; } else { vis = r < maxCards - 1; slot = r; } }
    else { vis = r < maxCards; slot = r; }
    float slotY = top + (vis ? slot : maxCards) * (CARD_H + 3);
    if (ci < 0) { if (!vis || fr < 0) continue; ci = fr; cards[ci].used = true; cards[ci].icao = d.a.icao; cards[ci].x = -CARD_W - 8; cards[ci].y = slotY; }
    Card &c = cards[ci]; c.d = d; c.leaving = false; c.rank = r;
    c.tx = vis ? 0 : -CARD_W - 12; c.ty = slotY;
  }
  for (int c = 0; c < MAX_AC; c++) if (cards[c].used) {
    Card &k = cards[c]; if (k.leaving) k.tx = -CARD_W - 12;
    k.x += (k.tx - k.x) * kx; k.y += (k.ty - k.y) * ky;
    if (k.leaving && k.x < -CARD_W - 2) k.used = false;
  }
}
static void drawCard(const Card &c, bool sel, uint32_t now) {
  int x = (int)lroundf(c.x), y = (int)lroundf(c.y); const DispAc &d = c.d; const Aircraft &a = d.a; bool st = d.stale;
  uint16_t tab = st ? RGB(95, 105, 120) : (c.rank == 0 ? C_GOLD : (c.rank < 3 ? C_ORANGE : C_CYAN));
  uint16_t tc = st ? C_DIM : C_WHITE;
  float p = 0.5f + 0.5f * sinf(now * 0.012f);
  if (sel) tab = lerp565(C_WHITE, C_MAGENTA, p);
  uint32_t sinceSel = now - selFlashAt;
  bool flash = sel && sinceSel < 900 && ((sinceSel / 110) & 1) == 0;
  if (flash) G->fillRect(x + 26, y, CARD_W - 26, CARD_H, RGB(130, 20, 120)); else shadeRect(x + 26, y, CARD_W - 26, CARD_H, 2);
  G->fillRect(x, y, 26, CARD_H, tab);
  if (st) { for (int i = 26; i < CARD_W; i += 6) { G->drawFastHLine(x + i, y, 3, tab); G->drawFastHLine(x + i, y + CARD_H - 1, 3, tab); } for (int j = 0; j < CARD_H; j += 6) G->drawFastVLine(x + CARD_W - 1, y + j, 3, tab); }
  else G->drawRect(x, y, CARD_W, CARD_H, tab);
  if (sel) G->drawRect(x + 1, y + 1, CARD_W - 2, CARD_H - 2, flash ? C_WHITE : tab);
  char b[24]; int tn = a.trackNo;
  if (tn < 100) { snprintf(b, sizeof(b), "%d", tn); txtC(x + 13, y + 8, b, C_BLACK, 2); } else { snprintf(b, sizeof(b), "%d", tn); txtC(x + 13, y + 11, b, C_BLACK, 1); }
  if (a.has & 8) snprintf(b, sizeof(b), "%s", a.callsign); else snprintf(b, sizeof(b), "%06lX", (unsigned long)a.icao);
  txt(x + 30, y + 3, b, tc); txt(x + 31, y + 3, b, tc);
  if (st) { snprintf(b, sizeof(b), "~%ds", (int)d.age); txtR(x + CARD_W - 4, y + 3, b, C_YELLOW); }
  else if (a.emerg) txtR(x + CARD_W - 4, y + 3, "EMG", C_RED);
  int cx = x + 30;
  G->setTextSize(1); G->setTextColor(tc); G->setCursor(cx, y + 13);
  if (a.has & 4) { snprintf(b, sizeof(b), "%03d", (int)lroundf(d.hdg) % 360); G->print(b); degMark(G->getCursorX(), y + 12, tc); G->print("  "); } else G->print("---   ");
  if (a.has & 2) { fmtAlt(b, sizeof(b), (int)d.alt); G->print(b); } else G->print("---");
  if (!st) {
    if (a.vrate > 300) G->fillTriangle(x + CARD_W - 8, y + 18, x + CARD_W - 12, y + 24, x + CARD_W - 4, y + 24, C_GREEN);
    else if (a.vrate < -300) G->fillTriangle(x + CARD_W - 8, y + 24, x + CARD_W - 12, y + 18, x + CARD_W - 4, y + 18, C_RED);
  }
  char s1[12], s2[12];
  if (a.has & 4) fmtSpd(s1, sizeof(s1), a.spd / 10.0f); else strcpy(s1, "---");
  fmtDist(s2, sizeof(s2), d.dist); snprintf(b, sizeof(b), "%s %s", s1, s2);
  txt(cx, y + 22, b, st ? C_DIM : C_CYAN);
}

// ============================================================================
// MAP PAGE
// ============================================================================
static void drawMapPage(const Snap &s, float dt, uint32_t now) {
  bool haveOwn = s.fix || s.hasLast; double oLat = s.fix ? s.lat : s.lastLat, oLon = s.fix ? s.lon : s.lastLon;
  if (!haveOwn) { oLat = DEFAULT_LAT; oLon = DEFAULT_LON; }
  double bx0 = 1e9, bx1 = -1e9, by0 = 1e9, by1 = -1e9;
  for (int i = 0; i < ndac; i++) { double x = wx0(dac[i].lon), y = wy0(dac[i].lat); bx0 = min(bx0, x); bx1 = max(bx1, x); by0 = min(by0, y); by1 = max(by1, y); }
  const DispAc *sel = NULL; for (int i = 0; i < ndac; i++) if (selIcao && dac[i].a.icao == selIcao) sel = &dac[i];
  const char *src = "GPS"; uint16_t srcCol = C_GREEN; double tcx, tcy;
  if (followSel && sel) { tcx = wx0(sel->lon); tcy = wy0(sel->lat); src = "FOLLOW"; srcCol = C_MAGENTA; }
  else if (haveOwn) { tcx = wx0(oLon); tcy = wy0(oLat); if (!s.fix) { src = "LAST FIX"; srcCol = C_YELLOW; } }
  else if (ndac > 0) { tcx = (bx0 + bx1) / 2; tcy = (by0 + by1) / 2; src = "FLEET CTR"; srcCol = C_ORANGE; }
  else { tcx = wx0(DEFAULT_LON); tcy = wy0(DEFAULT_LAT); src = "NO FIX"; srcCol = C_RED; }
  int mcx = SW / 2, mcy = (STATUS_H + SH - NAV_H) / 2;
  if (!mInit) { mcx0 = tcx; mcy0 = tcy; mInit = true; mzoom = mzoomT = clampf(cfg.zoomManual, (float)zMinAvail, (float)zMaxAvail + 0.9f); }
  double kc = 1.0 - exp(-dt * 6.0);
  double jump = (fabs(tcx - mcx0) + fabs(tcy - mcy0)) * pow(2.0, mzoom);
  if (jump > 4000) { mcx0 = tcx; mcy0 = tcy; } else { mcx0 += (tcx - mcx0) * kc; mcy0 += (tcy - mcy0) * kc; }
  mcLat = atan(sinh((0.5 - tcy / 256.0) * 2 * M_PI)) * RAD2DEG;
  float zLo = (float)zMinAvail, zHi = (float)zMaxAvail + 0.9f;
  if (cfg.autoZoom) {
    float hx = SW / 2 - 16, hy = (SH - STATUS_H - NAV_H) / 2 - 12, best = 99; int used = 0;
    for (int i = 0; i < ndac; i++) {
      const DispAc &d = dac[i];
      if (followSel && sel && &d != sel) continue;
      if (!(followSel && sel) && haveOwn && d.dist > FIT_RANGE_NM * 1852.0f) continue;
      double dx = fabs(wx0(d.lon) - tcx), dy = fabs(wy0(d.lat) - tcy);
      if (dx > 1e-9) best = min(best, log2f(hx / (float)dx));
      if (dy > 1e-9) best = min(best, log2f(hy / (float)dy));
      used++;
    }
    if (followSel && sel && haveOwn) {
      double dx = fabs(wx0(oLon) - tcx), dy = fabs(wy0(oLat) - tcy);
      if (dx > 1e-9) best = min(best, log2f(hx / (float)dx));
      if (dy > 1e-9) best = min(best, log2f(hy / (float)dy));
    }
    float tgt = used ? best : cfg.zoomManual;
    tgt = clampf(tgt, zLo, max(zLo, min(zHi, AUTO_ZOOM_MAX)));
    if (tgt < mzoomT || tgt > mzoomT + 0.35f || !used) mzoomT = tgt;
  } else mzoomT = clampf(mzoomT, zLo, zHi);
  mzoom += (mzoomT - mzoom) * (1.0f - expf(-dt * 5.0f));
  float zs = powf(2.0f, mzoom);
  if (mapOk && nSlots) renderMapTiles(mcx0, mcy0, mzoom, mcx, mcy);
  else { G->fillScreen(C_MAPBG); txtC(SW / 2, SH / 2 - 8, mapOk ? "MAP CACHE UNAVAILABLE" : "NO MAP TILES ON SD", C_DIM); }
  float mpp = 156543.03392f * cosf((float)mcLat * DEG2RAD) / zs;
  auto toScr = [&](double lat, double lon, int &sx, int &sy) { sx = mcx + (int)lroundf((float)((wx0(lon) - mcx0) * zs)); sy = mcy + (int)lroundf((float)((wy0(lat) - mcy0) * zs)); };
  int top = STATUS_H + 4; int maxCards = min((int)cfg.cards, (SH - STATUS_H - NAV_H - 8) / (CARD_H + 3));
  updateCards(dt, maxCards, top);
  for (int i = nOrd - 1; i >= 0; i--) {
    const DispAc &d = dac[ord[i].di]; const Aircraft &a = d.a; int sx, sy; toScr(d.lat, d.lon, sx, sy);
    bool isSel = (a.icao == selIcao);
    uint16_t fill = isSel ? C_MAGENTA : (d.stale ? C_GHOST : (i < 3 ? C_ORANGE : C_YELLOW));
    if (sx < -12 || sx > SW + 12 || sy < STATUS_H - 4 || sy > SH - NAV_H + 4) {
      float dx = sx - mcx, dy = sy - mcy; float hxx = SW / 2 - 10, hyy = (SH - STATUS_H - NAV_H) / 2 - 8;
      float t = min(hxx / max(fabsf(dx), 1.0f), hyy / max(fabsf(dy), 1.0f));
      int ex = mcx + (int)(dx * t), ey = mcy + (int)(dy * t); float ang = atan2f(dx, -dy), ca = cosf(ang), sa = sinf(ang);
      G->fillTriangle(ex + (int)(sa * 7), ey - (int)(ca * 7), ex + (int)(-ca * 4 - sa * 3), ey + (int)(-sa * 4 + ca * 3), ex + (int)(ca * 4 - sa * 3), ey + (int)(sa * 4 + ca * 3), fill);
      continue;
    }
    if (cfg.predict && (a.has & 4) && a.spd > 300) {
      float len = (a.spd / 10.0f) * 0.51444f * 60.0f / mpp; float h = d.hdg * DEG2RAD;
      if (len > 8) { int ex = sx + (int)(sinf(h) * len), ey = sy - (int)(cosf(h) * len); G->drawLine(sx + 1, sy, ex + 1, ey, C_BLACK); G->drawLine(sx, sy, ex, ey, fill); }
    }
    drawPlane(sx, sy, (a.has & 4) ? d.hdg : 0, 0.9f, fill, C_BLACK);
    if (d.stale) dottedCircle(sx, sy, 13, C_GHOST, now);
    if (isSel) { int rr = 15 + (int)(2.0f * sinf(now * 0.012f)); G->drawCircle(sx, sy, rr, C_WHITE); G->drawCircle(sx, sy, rr + 1, C_MAGENTA); }
    if (cfg.labels || isSel) {
      char b[16]; if (a.has & 8) snprintf(b, sizeof(b), "%s", a.callsign); else snprintf(b, sizeof(b), "%06lX", (unsigned long)a.icao);
      txtO(sx + 11, sy - 8, b, d.stale ? C_GHOST : C_WHITE);
      if (a.has & 2) { char al[12]; fmtAlt(al, sizeof(al), (int)d.alt); txtO(sx + 11, sy + 1, al, C_CYAN); }
    }
  }
  if (haveOwn) { int sx, sy; toScr(oLat, oLon, sx, sy); if (sx > -20 && sx < SW + 20 && sy > 0 && sy < SH) drawOwnship(sx, sy, gHeading, C_GREEN, !s.fix); }
  if (!haveOwn && ndac > 0) { G->drawLine(mcx - 9, mcy, mcx + 9, mcy, C_CYAN); G->drawLine(mcx, mcy - 9, mcx, mcy + 9, C_CYAN); G->drawCircle(mcx, mcy, 5, C_CYAN); }
  int order[MAX_AC], oc = 0; for (int c = 0; c < MAX_AC; c++) if (cards[c].used && cards[c].x > -CARD_W) order[oc++] = c;
  for (int a = 1; a < oc; a++) {
    int t = order[a]; float dd = fabsf(cards[t].ty - cards[t].y) + fabsf(cards[t].tx - cards[t].x); int b = a - 1;
    while (b >= 0 && fabsf(cards[order[b]].ty - cards[order[b]].y) + fabsf(cards[order[b]].tx - cards[order[b]].x) > dd) { order[b + 1] = order[b]; b--; }
    order[b + 1] = t;
  }
  for (int i = 0; i < oc; i++) drawCard(cards[order[i]], cards[order[i]].icao == selIcao, now);
  { float m = mpp * 60.0f; float unit = cfg.units ? 1000.0f : 1852.0f; float v = m / unit, p = powf(10.0f, floorf(log10f(v))); float f = v / p; float nice = f >= 5 ? 5 : (f >= 2 ? 2 : 1); float val = nice * p;
    int px = (int)(val * unit / mpp); int y = SH - NAV_H - 12; shadeRect(4, y - 12, px + 40, 20, 1);
    G->drawFastHLine(8, y + 4, px, C_WHITE); G->drawFastVLine(8, y, 5, C_WHITE); G->drawFastVLine(8 + px, y, 5, C_WHITE);
    char b[16]; snprintf(b, sizeof(b), val >= 1 ? "%.0f%s" : "%.1f%s", val, cfg.units ? "km" : "nm"); txt(12 + px, y - 3, b, C_WHITE); }
  { char b[24]; int bw = tw(src) + 10; shadeRect(SW - bw - 4, STATUS_H + 3, bw, 13, 1); txtR(SW - 9, STATUS_H + 6, src, srcCol);
    snprintf(b, sizeof(b), "Z%.1f %s", mzoom, cfg.autoZoom ? "AUTO" : "MAN"); int w2 = tw(b) + 10; shadeRect(SW - w2 - 4, STATUS_H + 17, w2, 13, 1); txtR(SW - 9, STATUS_H + 20, b, cfg.autoZoom ? C_GREEN : C_YELLOW); }
  if (sel) {
    char b[48]; shadeRect(0, SH - NAV_H - 34, SW, 22, 1);
    snprintf(b, sizeof(b), "%s  %06lX  SQK %04u", (sel->a.has & 8) ? sel->a.callsign : "-------", (unsigned long)sel->a.icao, sel->a.squawk); txt(4, SH - NAV_H - 31, b, C_WHITE);
    snprintf(b, sizeof(b), sel->stale ? "PREDICTED  %ds since fix   OK: details" : "VS %+d fpm   OK: details", sel->stale ? (int)sel->age : (int)sel->a.vrate);
    txt(4, SH - NAV_H - 21, b, sel->stale ? C_YELLOW : C_CYAN);
  }
}

// ============================================================================
// AIRCRAFT DETAIL PAGE
// ============================================================================
#define CELL_H 32
struct Cell { const char *l; char v[24]; uint16_t c; uint8_t sz; };
static void drawDetailPage(const Snap &s, float dt, uint32_t now) {
  const DispAc *d = NULL; for (int i = 0; i < ndac; i++) if (dac[i].a.icao == selIcao) d = &dac[i];
  G->fillScreen(C_BG);
  if (!d) return;
  const Aircraft &a = d->a; const CRange *cr = countryOf(a.icao);
  char code[4] = ""; if ((a.has & 8) && isalpha((uint8_t)a.callsign[0]) && isalpha((uint8_t)a.callsign[1]) && isalpha((uint8_t)a.callsign[2])) { for (int i = 0; i < 3; i++) code[i] = toupper(a.callsign[i]); code[3] = 0; }
  assetWant(code, cr ? cr->iso : "");
  Cell cells[14]; int n = 0;
  auto C = [&](const char *l, uint16_t col, uint8_t sz) -> Cell & { Cell &c = cells[n++]; c.l = l; c.v[0] = 0; c.c = col; c.sz = sz; return c; };
  { Cell &c = C("REGISTRATION", C_WHITE, 2); if (!usNNumber(a.icao, c.v, sizeof(c.v))) strcpy(c.v, "N/A"); }
  { Cell &c = C("COUNTRY", C_WHITE, 1); snprintf(c.v, sizeof(c.v), "%s", cr ? cr->name : "Unknown"); }
  { Cell &c = C("CATEGORY", C_WHITE, 1); snprintf(c.v, sizeof(c.v), "%s", categoryName(a.cat)); }
  { Cell &c = C("BARO ALT", C_CYAN, 2); if (a.has & 2) snprintf(c.v, sizeof(c.v), cfg.units ? "%d m" : "%d ft", cfg.units ? (int)(d->alt * 0.3048f) : (int)d->alt); else strcpy(c.v, "---"); }
  { Cell &c = C("VERT SPEED", a.vrate > 300 ? C_GREEN : (a.vrate < -300 ? C_RED : C_WHITE), 2); if (cfg.units) snprintf(c.v, sizeof(c.v), "%+.1f m/s", a.vrate * 0.00508f); else snprintf(c.v, sizeof(c.v), "%+d fpm", (int)a.vrate); }
  { Cell &c = C("TRACK", C_WHITE, 2); if (a.has & 4) snprintf(c.v, sizeof(c.v), "%03d deg", (int)lroundf(d->hdg) % 360); else strcpy(c.v, "---"); }
  { Cell &c = C("GROUND SPD", C_WHITE, 2); if (a.has & 4) fmtSpd(c.v, sizeof(c.v), a.spd / 10.0f); else strcpy(c.v, "---"); }
  { Cell &c = C("ICAO 24-BIT", C_WHITE, 2); snprintf(c.v, sizeof(c.v), "%06lX", (unsigned long)a.icao); }
  { Cell &c = C("SQUAWK", a.emerg ? C_RED : C_WHITE, 2); snprintf(c.v, sizeof(c.v), "%04u", a.squawk); }
  { Cell &c = C("LATITUDE", C_WHITE, 2); snprintf(c.v, sizeof(c.v), "%.4f", d->lat); }
  { Cell &c = C("LONGITUDE", C_WHITE, 2); snprintf(c.v, sizeof(c.v), "%.4f", d->lon); }
  { Cell &c = C("DISTANCE", C_WHITE, 2); fmtDist(c.v, sizeof(c.v), d->dist); }
  { Cell &c = C("SIGNAL", C_WHITE, 2); snprintf(c.v, sizeof(c.v), "%d dBm", (int)a.rssi); }
  { Cell &c = C("DATA", d->stale ? C_YELLOW : C_GREEN, 2); if (d->stale) snprintf(c.v, sizeof(c.v), "PRED %ds", (int)d->age); else strcpy(c.v, "LIVE"); }
  int gridTop = STATUS_H + 46, avail = SH - NAV_H - gridTop, rows = (n + 1) / 2, vis = max(1, avail / CELL_H), maxRow = max(0, rows - vis);
  detRow = clampi(detRow, 0, maxRow);
  detCur += ((float)detRow - detCur) * (1.0f - expf(-dt * 12.0f));
  int cw = SW / 2;
  for (int i = 0; i < n; i++) {
    int row = i / 2, col = i % 2; int y = gridTop + (int)lroundf((row - detCur) * CELL_H), x = col * cw + 4;
    if (y < gridTop - CELL_H || y > SH) continue;
    G->drawFastHLine(x - 2, y + CELL_H - 2, cw - 4, RGB(30, 42, 60));
    txt(x, y + 2, cells[i].l, C_DIM);
    if (i == 1 && flagA.state == 2 && cr && !strcmp(flagA.key, cr->iso)) { blitFit(flagA.px, flagA.w, flagA.h, flagA.stride, x, y + 11, 20, 14); txt(x + 24, y + 14, cells[i].v, cells[i].c, cells[i].sz); }
    else txt(x, cells[i].sz == 2 ? y + 12 : y + 14, cells[i].v, cells[i].c, cells[i].sz);
  }
  // banner (drawn over scrolled content)
  G->fillRect(0, STATUS_H, SW, 46, C_PANEL); G->drawFastHLine(0, STATUS_H + 45, SW, C_LINE);
  int bx = 4, by = STATUS_H + 3, bw = SW / 2 - 8, bh = 40;
  G->drawRect(bx, by, bw, bh, C_LINE);
  if (code[0] && logoA.state == 2 && !strcmp(logoA.key, code)) blitFit(logoA.px, logoA.w, logoA.h, logoA.stride, bx + 2, by + 2, bw - 4, bh - 4);
  else txtC(bx + bw / 2, by + 12, code[0] ? code : "---", C_DIM, 3);
  char b[16]; if (a.has & 8) snprintf(b, sizeof(b), "%s", a.callsign); else snprintf(b, sizeof(b), "%06lX", (unsigned long)a.icao);
  txt(SW / 2 + 2, STATUS_H + 8, b, C_WHITE, 2);
  txt(SW / 2 + 2, STATUS_H + 28, d->stale ? "PREDICTED PATH" : "LIVE DATA", d->stale ? C_YELLOW : C_GREEN);
  if (maxRow > 0) { int th = max(8, (SH - NAV_H - gridTop) * vis / rows); int ty = gridTop + (int)((SH - NAV_H - gridTop - th) * detCur / maxRow); G->fillRect(SW - 3, ty, 2, th, C_LINE); }
}

// ============================================================================
// INSTRUMENTS
// ============================================================================
static void drawAttitude(int cx, int cy, int r, float pitch, float roll) {
  float rr = roll * DEG2RAD, sr = sinf(rr), cr = cosf(rr), ppd = r / 30.0f, pp = pitch * ppd;
  for (int dy = -r; dy <= r; dy++) {
    int y = cy + dy; if (y < 0 || y >= SH) continue;
    int hw = (int)sqrtf((float)(r * r - dy * dy));
    int x0 = max(cx - hw, 0), x1 = min(cx + hw, SW - 1); if (x0 > x1) continue;
    float sv = (x0 - cx) * -sr - dy * cr + pp;
    uint16_t *row = FB + y * SW + x0;
    for (int x = x0; x <= x1; x++) { *row++ = (fabsf(sv) < 1.2f) ? C_WHITE : (sv > 0 ? C_SKY : C_GROUND); sv -= sr; }
  }
  float hx = cr, hy = -sr, nx = -sr, ny = -cr;
  for (int m = -30; m <= 30; m += 10) {
    if (!m) continue; float d = (m - pitch) * ppd; if (fabsf(d) > r - 16) continue;
    float px = cx + nx * d, py = cy + ny * d; float L = (m % 20 == 0) ? 20 : 11;
    G->drawLine((int)(px - hx * L), (int)(py - hy * L), (int)(px + hx * L), (int)(py + hy * L), C_WHITE);
  }
  G->drawCircle(cx, cy, r, C_WHITE); G->drawCircle(cx, cy, r + 1, C_LINE);
  const int ticks[] = {-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60};
  for (int i = 0; i < 11; i++) { int t = ticks[i]; float a = t * DEG2RAD; int l = (t % 30 == 0) ? 9 : 5; G->drawLine(cx + (int)(sinf(a) * (r - 1)), cy - (int)(cosf(a) * (r - 1)), cx + (int)(sinf(a) * (r - l)), cy - (int)(cosf(a) * (r - l)), C_WHITE); }
  float a = -roll * DEG2RAD, sa = sinf(a), ca = cosf(a);
  G->fillTriangle(cx + (int)(sa * (r - 2)), cy - (int)(ca * (r - 2)), cx + (int)(sa * (r - 12) - ca * 5), cy - (int)(ca * (r - 12) + sa * 5), cx + (int)(sa * (r - 12) + ca * 5), cy - (int)(ca * (r - 12) - sa * 5), C_YELLOW);
  G->fillRect(cx - 32, cy - 1, 22, 3, C_YELLOW); G->fillRect(cx + 10, cy - 1, 22, 3, C_YELLOW); G->fillRect(cx - 10, cy - 1, 3, 8, C_YELLOW); G->fillRect(cx + 7, cy - 1, 3, 8, C_YELLOW); G->fillRect(cx - 2, cy - 2, 5, 5, C_YELLOW);
}
static void drawHeadingDial(int cx, int cy, int r, float hdg, float trk, bool trkOk, bool magCal) {
  G->fillCircle(cx, cy, r, C_PANEL); G->drawCircle(cx, cy, r, C_WHITE); G->drawCircle(cx, cy, r + 1, C_LINE);
  for (int d = 0; d < 360; d += 10) {
    float a = (d - hdg) * DEG2RAD, sa = sinf(a), ca = cosf(a); int l = (d % 30 == 0) ? 8 : 4;
    G->drawLine(cx + (int)(sa * (r - 1)), cy - (int)(ca * (r - 1)), cx + (int)(sa * (r - l)), cy - (int)(ca * (r - l)), d % 90 == 0 ? C_YELLOW : C_WHITE);
    if (d % 30 == 0) {
      char b[4]; const char *lab = d == 0 ? "N" : d == 90 ? "E" : d == 180 ? "S" : d == 270 ? "W" : (snprintf(b, 4, "%d", d / 10), b);
      txtC(cx + (int)(sa * (r - 17)), cy - (int)(ca * (r - 17)) - 3, lab, d % 90 == 0 ? C_CYAN : C_WHITE);
    }
  }
  if (trkOk) { float a = (trk - hdg) * DEG2RAD, sa = sinf(a), ca = cosf(a); G->fillTriangle(cx + (int)(sa * (r + 1)), cy - (int)(ca * (r + 1)), cx + (int)(sa * (r - 8) - ca * 4), cy - (int)(ca * (r - 8) + sa * 4), cx + (int)(sa * (r - 8) + ca * 4), cy - (int)(ca * (r - 8) - sa * 4), C_MAGENTA); }
  drawPlane(cx, cy, 0, 1.4f, C_YELLOW, C_BLACK);
  G->fillTriangle(cx, cy - r - 5, cx - 5, cy - r + 3, cx + 5, cy - r + 3, C_RED);
  char b[12]; snprintf(b, sizeof(b), "%03d", (int)lroundf(hdg) % 360);
  G->fillRect(cx - 19, cy - r + 14, 38, 12, C_BLACK); txtC(cx, cy - r + 16, b, C_GREEN);
  if (magCal) txtC(cx, cy + r / 2 + 2, "MAG UNCAL", C_RED);
}
static void drawInstrPage(const Snap &s) {
  G->fillScreen(C_BG);
  bool land = SW > SH; int aCx, aCy, aR, hCx, hCy, hR, rx, ry;
  if (!land) { aR = 80; aCx = SW / 2; aCy = STATUS_H + 6 + aR; hR = 50; hCx = SW / 2; hCy = aCy + aR + 10 + hR; rx = 4; ry = hCy - 30; }
  else { aR = 88; aCx = 94; aCy = (STATUS_H + SH - NAV_H) / 2; hR = 62; hCx = SW - 70; hCy = STATUS_H + 8 + hR; rx = 188; ry = hCy + hR + 8; }
  drawAttitude(aCx, aCy, aR, gPitch, gRoll);
  drawHeadingDial(hCx, hCy, hR, gHeading, s.course, s.fix && s.spdKt > 2, !cfg.magOk);
  char b[32]; int line = 11;
  int lx = land ? rx : 4, rx2 = land ? rx : SW - 66, y1 = ry, y2;
  auto row = [&](int x, int y, const char *l, const char *v, uint16_t c) { txt(x, y, l, C_DIM); txt(x + 30, y, v, c); };
  snprintf(b, sizeof(b), "%+.0f", gPitch); row(lx, y1, "PIT", b, C_WHITE); y1 += line;
  snprintf(b, sizeof(b), "%+.0f", gRoll); row(lx, y1, "ROL", b, C_WHITE); y1 += line;
  snprintf(b, sizeof(b), "%.2fg", s.gMag); row(lx, y1, "G", b, C_WHITE); y1 += line;
  y2 = land ? y1 : ry;
  fmtSpd(b, sizeof(b), s.spdKt); row(rx2, y2, "GS", s.fix ? b : "--", C_CYAN); y2 += line;
  snprintf(b, sizeof(b), cfg.units ? "%dm" : "%dft", (int)(cfg.units ? s.altM : s.altM * 3.28084f)); row(rx2, y2, "ALT", s.fix ? b : "--", C_CYAN); y2 += line;
  snprintf(b, sizeof(b), "%03d", (int)s.course); row(rx2, y2, "TRK", s.fix ? b : "--", C_MAGENTA);
  txt(4, STATUS_H + 3, "LOCK", C_DIM);
}

// ============================================================================
// TRAFFIC / STATUS / SETTINGS / CAL PAGES
// ============================================================================
static void drawTrafficPage(const Snap &s) {
  G->fillScreen(C_BG);
  txt(4, STATUS_H + 3, "TRAFFIC", C_CYAN); char b[24]; snprintf(b, sizeof(b), "%d aircraft", nOrd); txtR(SW - 4, STATUS_H + 3, b, C_DIM);
  int y0 = STATUS_H + 16, rh = 12, rows = (SH - NAV_H - y0 - 2) / rh - 1;
  G->fillRect(0, y0, SW, rh, C_PANEL); txt(2, y0 + 2, "#", C_DIM); txt(16, y0 + 2, "CALL", C_DIM); txt(66, y0 + 2, "ALT", C_DIM); txt(108, y0 + 2, "SPD", C_DIM); txt(140, y0 + 2, "HDG", C_DIM); txt(172, y0 + 2, "DST", C_DIM);
  if (nOrd == 0) { txtC(SW / 2, SH / 2, "NO AIRCRAFT TRACKED", C_DIM); return; }
  trafCursor = clampi(trafCursor, 0, nOrd - 1);
  int first = clampi(trafCursor - rows / 2, 0, max(0, nOrd - rows));
  for (int r = 0; r < rows && first + r < nOrd; r++) {
    const DispAc &d = dac[ord[first + r].di]; const Aircraft &a = d.a; int y = y0 + rh * (r + 1); bool cur = (first + r == trafCursor);
    if (cur) { G->fillRect(0, y, SW, rh, RGB(30, 60, 100)); selIcao = a.icao; }
    else if (r & 1) G->fillRect(0, y, SW, rh, RGB(12, 18, 28));
    uint16_t c = d.stale ? C_DIM : (cur ? C_WHITE : C_CYAN); char t[16];
    snprintf(t, sizeof(t), "%d", a.trackNo % 100); txt(2, y + 2, t, C_ORANGE);
    if (a.has & 8) snprintf(t, sizeof(t), "%s", a.callsign); else snprintf(t, sizeof(t), "%06lX", (unsigned long)a.icao); txt(16, y + 2, t, c);
    if (a.has & 2) fmtAlt(t, sizeof(t), (int)d.alt); else strcpy(t, "---"); txt(66, y + 2, t, c);
    if (a.has & 4) { fmtSpd(t, sizeof(t), a.spd / 10.0f); txt(108, y + 2, t, c); snprintf(t, sizeof(t), "%03d", (int)lroundf(d.hdg) % 360); txt(140, y + 2, t, c); } else { txt(108, y + 2, "---", c); txt(140, y + 2, "---", c); }
    fmtDist(t, sizeof(t), d.dist); txt(172, y + 2, t, c);
    if (!d.stale) { if (a.vrate > 300) G->fillTriangle(SW - 6, y + 3, SW - 9, y + 9, SW - 3, y + 9, C_GREEN); else if (a.vrate < -300) G->fillTriangle(SW - 6, y + 9, SW - 9, y + 3, SW - 3, y + 3, C_RED); }
  }
}
static void rowAdd(StatRow *rows, int &n, const char *l, uint16_t c, const char *f, ...) {
  if (n >= 32) return;
  StatRow &r = rows[n++]; strncpy(r.l, l, 7); r.l[7] = 0;
  va_list ap; va_start(ap, f); vsnprintf(r.v, sizeof(r.v), f, ap); va_end(ap); r.c = c;
}
static void drawStatusPage(const Snap &s, uint32_t now) {
  G->fillScreen(C_BG); txt(4, STATUS_H + 3, "SYSTEM STATUS", C_CYAN);
  StatRow rows[32]; int n = 0;
  int y, m, d, hh, mm, ss; uint32_t le = s.localEpoch + (now - s.epochMs) / 1000; epochToCivil(le, y, m, d, hh, mm, ss);
  rowAdd(rows, n, "FIX", s.fix ? C_GREEN : C_RED, s.fix ? "3D / HDOP %.1f" : "SEARCHING", s.hdop);
  rowAdd(rows, n, "SATS", C_WHITE, "%d used / %d view", s.satsUsed, s.satsView);
  rowAdd(rows, n, "LAT", C_WHITE, "%.5f", s.fix ? s.lat : s.lastLat); rowAdd(rows, n, "LON", C_WHITE, "%.5f", s.fix ? s.lon : s.lastLon);
  rowAdd(rows, n, "ALT", C_WHITE, "%.0f m", s.altM); rowAdd(rows, n, "SPEED", C_WHITE, "%.1f kt", s.spdKt); rowAdd(rows, n, "COURSE", C_WHITE, "%.0f deg", s.course);
  if (s.timeValid) { rowAdd(rows, n, "DATE", C_WHITE, "%04d-%02d-%02d", y, m, d); rowAdd(rows, n, "GMT+8", C_WHITE, "%02d:%02d:%02d", hh, mm, ss); } else rowAdd(rows, n, "TIME", C_RED, "waiting for GNSS");
  rowAdd(rows, n, "HDG", C_GREEN, "%.0f deg", gHeading); rowAdd(rows, n, "ATT", C_WHITE, "P%+.0f R%+.0f", gPitch, gRoll);
  rowAdd(rows, n, "ACCEL", C_WHITE, "%.2f %.2f %.2f", s.acc[0], s.acc[1], s.acc[2]);
  rowAdd(rows, n, "MAG G", C_WHITE, "%.2f %.2f %.2f", s.mag[0], s.mag[1], s.mag[2]);
  rowAdd(rows, n, "IMU", s.imuOk ? (cfg.accOk ? C_GREEN : C_YELLOW) : C_RED, "%s", s.imuOk ? (cfg.accOk ? "OK calibrated" : "OK uncalibrated") : "NOT FOUND");
  rowAdd(rows, n, "COMPAS", s.magOk ? (cfg.magOk ? C_GREEN : C_YELLOW) : C_RED, "%s", s.magOk ? (cfg.magOk ? "OK calibrated" : "OK uncalibrated") : "NOT FOUND");
  rowAdd(rows, n, "BATT", C_WHITE, "%d mV  %d%%", s.batMv, s.batPct); rowAdd(rows, n, "POWER", s.charge ? C_YELLOW : C_WHITE, "%s", s.charge == 2 ? "FULL" : (s.charge == 1 ? "CHARGING" : "BATTERY"));
  rowAdd(rows, n, "ADS-B", s.adsbOk ? C_GREEN : C_RED, "%s %d pkt/s", s.adsbOk ? "LINK" : "NO LINK", s.adsbRate); rowAdd(rows, n, "TRACK", C_WHITE, "%d aircraft", s.nTracked);
  rowAdd(rows, n, "SD", s.sdOk ? C_GREEN : C_RED, s.sdOk ? "%lu MB" : "NOT MOUNTED", (unsigned long)s.sdMB);
  rowAdd(rows, n, "MAP", mapOk ? C_WHITE : C_RED, "%s z%d-%d", nMapSets ? mapDirs[curSet] : "-", zMinAvail, zMaxAvail);
  rowAdd(rows, n, "TILES", C_WHITE, "%d slots %s", nSlots, tShift ? "(half-res)" : "");
  rowAdd(rows, n, "LOADS", C_WHITE, "%lu ok %lu miss", (unsigned long)tileLoads, (unsigned long)tileMisses);
  rowAdd(rows, n, "FPS", C_GREEN, "%.1f", fps); rowAdd(rows, n, "PSRAM", C_WHITE, "%u KB free", (unsigned)(ESP.getFreePsram() / 1024)); rowAdd(rows, n, "HEAP", C_WHITE, "%u KB free", (unsigned)(ESP.getFreeHeap() / 1024));
  bool land = SW > SH; int cols = land ? 2 : 1, per = (n + cols - 1) / cols, rh = 10, y0 = STATUS_H + 16;
  for (int i = 0; i < n; i++) { int col = i / per, row = i % per; int x = col * (SW / cols) + 4, yy = y0 + row * rh; txt(x, yy, rows[i].l, C_DIM); txt(x + 40, yy, rows[i].v, rows[i].c); }
}
static void drawSettingsPage(float dt) {
  G->fillScreen(C_BG);
  int y0 = STATUS_H + 16, rh = 18, vis = (SH - NAV_H - y0) / rh;
  int first = clampi(setCursor - vis / 2, 0, max(0, SI_COUNT - vis));
  setScrollCur += ((float)first - setScrollCur) * (1.0f - expf(-dt * 12.0f));
  bool valMode = (curMode() == M_VALUE);
  for (int i = 0; i < SI_COUNT; i++) {
    int y = y0 + (int)lroundf((i - setScrollCur) * rh);
    if (y < y0 - rh || y > SH) continue;
    bool cur = (i == setCursor);
    if (cur) { G->fillRect(0, y, SW, rh - 2, valMode ? RGB(70, 50, 10) : RGB(30, 60, 100)); G->drawRect(0, y, SW, rh - 2, valMode ? C_ORANGE : C_CYAN); }
    char b[24]; settingValue(i, b, sizeof(b));
    txt(6, y + 5, SET_NAMES[i], cur ? C_WHITE : C_DIM); txtR(SW - 6, y + 5, b, cur ? (valMode ? C_ORANGE : C_CYAN) : C_WHITE);
  }
  G->fillRect(0, STATUS_H, SW, 16, C_BG); txt(4, STATUS_H + 3, "SETTINGS", C_CYAN);
}
static void drawCalScreen(const Snap &s) {
  G->fillScreen(C_BG); bool imuC = s.calMode == 1;
  txtC(SW / 2, STATUS_H + 8, imuC ? "IMU CALIBRATION" : "COMPASS CALIBRATION", C_CYAN, SW >= 300 ? 2 : 1);
  char b[40];
  if (imuC) { snprintf(b, sizeof(b), "Position %d of 6", min(s.calStep + 1, 6)); txtC(SW / 2, STATUS_H + 32, b, C_DIM); }
  int cx = SW / 2, cy = STATUS_H + 90; int st = imuC ? s.calStep : 0; int w = 40, h = 70; bool flat = imuC && st < 2;
  if (!imuC) { w = 44; h = 74; }
  if (flat) { G->drawRect(cx - 45, cy - 14, 90, 28, C_WHITE); G->fillTriangle(cx, cy - 12, cx - 5, cy - 4, cx + 5, cy - 4, C_YELLOW); txtC(cx, cy + 4, st == 0 ? "SCREEN UP" : "SCREEN DOWN", st == 0 ? C_GREEN : C_ORANGE); }
  else if (imuC && st >= 4) { G->drawRect(cx - 35, cy - 20, 70, 40, C_WHITE); drawArrow(st == 4 ? cx + 30 : cx - 30, cy, st == 4 ? 1 : 3, C_YELLOW); txtC(cx, cy - 4, st == 4 ? "RIGHT EDGE UP" : "LEFT EDGE UP", C_GREEN); }
  else { G->drawRect(cx - w / 2, cy - h / 2, w, h, C_WHITE); bool inv = (imuC && st == 3); drawArrow(cx, inv ? cy + h / 2 - 8 : cy - h / 2 + 8, inv ? 2 : 0, C_YELLOW); if (!imuC) { G->drawCircle(cx, cy, 24, C_MAGENTA); drawArrow(cx + 24, cy, 1, C_MAGENTA); } }
  int ty = cy + 50;
  txtC(SW / 2, ty, s.calMsg, s.calState == CAL_FAIL ? C_RED : (s.calState == CAL_DONE ? C_GREEN : C_WHITE));
  G->drawRect(20, ty + 20, SW - 40, 12, C_WHITE); G->fillRect(22, ty + 22, (SW - 44) * s.calProgress / 100, 8, s.calState == CAL_FAIL ? C_RED : C_GREEN);
  if (!imuC) { for (int i = 0; i < 3; i++) { const char *ax[] = {"X", "Y", "Z"}; int w2 = (int)clampf(s.magSpan[i] / 0.5f * (SW - 80), 0, SW - 80); txt(20, ty + 40 + i * 12, ax[i], C_DIM); G->fillRect(34, ty + 41 + i * 12, w2, 6, s.magSpan[i] >= 0.35f ? C_GREEN : C_ORANGE); } }
  const char *hint = imuC ? "Move to each position - detected automatically" : (s.calState == CAL_WAIT ? "OK: start" : (s.calState == CAL_COLLECT ? "OK: finish early" : ""));
  txtC(SW / 2, SH - NAV_H - 14, hint, C_YELLOW);
}

// ============================================================================
// STATUS BAR / NAV BAR
// ============================================================================
static void drawStatusBar(const Snap &s, uint32_t now) {
  bool over = (page == P_MAP && !s.calMode);
  if (over) shadeRect(0, 0, SW, STATUS_H, 2); else G->fillRect(0, 0, SW, STATUS_H, C_PANEL);
  G->drawFastHLine(0, STATUS_H - 1, SW, C_LINE);
  char b[24]; int x = 4, y = 6;
  uint16_t gc = s.fix ? C_GREEN : (s.hasLast ? C_YELLOW : C_RED);
  if (!s.fix && (now / 500) & 1) gc = C_DIM;
  G->fillCircle(x + 3, y + 3, 3, gc); x += 10;
  snprintf(b, sizeof(b), "%d/%d", s.satsUsed, s.satsView); txt(x, y, b, C_WHITE); x += tw(b) + 8;
  drawPlane(x + 5, y + 4, 0, 0.55f, C_YELLOW, C_BLACK); x += 14;
  snprintf(b, sizeof(b), "%d", s.nTracked); txt(x, y, b, C_WHITE); x += tw(b) + 6;
  txt(x, y, "A", s.adsbOk ? C_GREEN : C_RED); x += 8; txt(x, y, "S", s.sdOk ? C_GREEN : C_RED); x += 8;
  int bx = SW - 4 - 22; G->drawRect(bx, 5, 20, 10, C_WHITE); G->fillRect(bx + 20, 8, 2, 4, C_WHITE);
  uint16_t bc = s.batPct > 40 ? C_GREEN : (s.batPct > 15 ? C_YELLOW : C_RED);
  G->fillRect(bx + 1, 6, (18 * s.batPct) / 100, 8, bc);
  snprintf(b, sizeof(b), "%d%%", s.batPct); txtR(bx - 3, y, b, C_WHITE);
  int rl = bx - 3 - tw(b);
  if (s.charge) { int px = rl - 11, py = 4; G->fillTriangle(px + 6, py, px + 1, py + 7, px + 5, py + 7, C_YELLOW); G->fillTriangle(px + 4, py + 5, px + 8, py + 5, px + 3, py + 12, C_YELLOW); rl = px - 2; }
  if (s.timeValid) {
    int yy, mo, d, hh, mm, ss; uint32_t le = s.localEpoch + (now - s.epochMs) / 1000; epochToCivil(le, yy, mo, d, hh, mm, ss);
    if (SW >= 300) snprintf(b, sizeof(b), "%02d/%02d %02d:%02d:%02d", d, mo, hh, mm, ss); else snprintf(b, sizeof(b), "%02d:%02d:%02d", hh, mm, ss);
    int w = tw(b); txt(x + (rl - x - w) / 2, y, b, C_CYAN);
  } else { int w = tw("--:--:--"); txt(x + (rl - x - w) / 2, y, "--:--:--", C_DIM); }
}
static void modeLabels(int mode, const char *&u, const char *&r) {
  switch (mode) {
    case M_PAGE: u = "PREV PAGE"; r = "NEXT PAGE"; break;
    case M_SELECT: u = "PREV AC"; r = "NEXT AC"; break;
    case M_ZOOM: u = "ZOOM IN"; r = "ZOOM OUT"; break;
    case M_BRIGHT: u = "BRIGHTER"; r = "DIMMER"; break;
    case M_SCROLL: u = "UP"; r = "DOWN"; break;
    case M_ITEM: u = "PREV ITEM"; r = "NEXT ITEM"; break;
    default: u = "RAISE"; r = "LOWER"; break;
  }
}
static void drawNavBar(const Snap &s) {
  int y0 = SH - NAV_H; bool over = (page == P_MAP && !s.calMode);
  if (over) shadeRect(0, y0, SW, NAV_H, 2); else G->fillRect(0, y0, SW, NAV_H, C_PANEL);
  G->drawFastHLine(0, y0, SW, C_LINE);
  if (toastUntil > millis()) { int w = tw(toast) + 12; shadeRect(SW / 2 - w / 2, y0 - 18, w, 14, 1); G->drawRect(SW / 2 - w / 2, y0 - 18, w, 14, C_YELLOW); txtC(SW / 2, y0 - 15, toast, C_YELLOW); }
  if (s.calMode) { txt(6, y0 + 7, s.calMode == 1 ? "AUTO" : "OK: NEXT", C_GREEN); txtR(SW - 6, y0 + 7, "PWR: CANCEL", C_RED); return; }
  int mode = curMode(); const char *lu, *lr; modeLabels(mode, lu, lr);
  int ob = cfg.btnInvert ? (orient + 2) & 3 : orient;
  bool land = (ob & 1);
  bool upLeft = land ? (ob == 3) : (ob == 0);     // landscape: left/right buttons are swapped vs portrait
  int du, dr;
  if (!land) { du = (ob == 0) ? 0 : 2; dr = (du + 2) & 3; }
  else { du = -1; dr = -1; }
  const char *lL = upLeft ? lu : lr, *lR = upLeft ? lr : lu;
  int dL = land ? 3 : (upLeft ? du : dr), dR = land ? 1 : (upLeft ? dr : du);
  int ly = y0 + 7, cyy = y0 + NAV_H / 2 + 1;
  drawArrow(9, cyy, dL, C_CYAN); txt(18, ly, lL, C_WHITE);
  drawArrow(SW - 9, cyy, dR, C_CYAN); txtR(SW - 18, ly, lR, C_WHITE);
  static const uint16_t MC[] = {C_CYAN, C_MAGENTA, C_GREEN, C_YELLOW, C_ORANGE, C_ORANGE, C_RED};
  char b[16];
  switch (mode) {
    case M_PAGE: snprintf(b, sizeof(b), "PAGE %d/%d", page + 1, P_COUNT); break;
    case M_SELECT: snprintf(b, sizeof(b), selIcao ? "SELECT" : "SELECT -"); break;
    case M_ZOOM: snprintf(b, sizeof(b), cfg.autoZoom ? "ZOOM AUTO" : "ZOOM MAN"); break;
    case M_BRIGHT: snprintf(b, sizeof(b), "BRT %d%%", cfg.bright); break;
    case M_SCROLL: snprintf(b, sizeof(b), page == P_DETAIL ? "DETAIL" : "SCROLL"); break;
    case M_ITEM: snprintf(b, sizeof(b), "ITEM"); break;
    default: snprintf(b, sizeof(b), "VALUE"); break;
  }
  int cw = max(62, tw(b) + 10); int cx = SW / 2;
  G->fillRoundRect(cx - cw / 2, y0 + 3, cw, NAV_H - 6, 4, MC[mode]); txtC(cx, ly, b, C_BLACK);
}

// ============================================================================
// INPUT
// ============================================================================
static void dirAction(int which) {   // 0 = Up button, 1 = Right/Down button
  int mode = curMode(); bool valueLike = (mode == M_ZOOM || mode == M_BRIGHT || mode == M_VALUE);
  int step = valueLike ? (which == 0 ? 1 : -1) : (which == 0 ? -1 : 1);
  switch (mode) {
    case M_PAGE: page = (page + P_COUNT + step) % P_COUNT; modeIdx = 0; if (page == P_TRAFFIC) trafCursor = 0; break;
    case M_SELECT: selectPlane(step); break;
    case M_ZOOM: cfg.autoZoom = 0; mzoomT = clampf(mzoomT + step * 0.5f, (float)zMinAvail, (float)zMaxAvail + 0.9f); cfg.zoomManual = mzoomT; markCfg(); break;
    case M_BRIGHT: cfg.bright = clampi(cfg.bright + step * 5, 5, 100); applyBrightness(); markCfg(); break;
    case M_SCROLL: if (page == P_DETAIL) detRow = max(0, detRow + step); else trafCursor = max(0, trafCursor + step); break;
    case M_ITEM: setCursor = (setCursor + SI_COUNT + step) % SI_COUNT; break;
    case M_VALUE: adjustSetting(setCursor, step); break;
  }
}
static void okClick() {
  if (snap.calMode) { calCmd = 3; return; }
  if (page == P_DETAIL) { page = P_MAP; modeIdx = 0; return; }
  switch (curMode()) {
    case M_SELECT: if (selIcao) { page = P_DETAIL; modeIdx = 0; detRow = 0; detCur = 0; } break;
    case M_ZOOM: cfg.autoZoom ^= 1; markCfg(); break;
    case M_ITEM: case M_VALUE: activateSetting(setCursor, false); break;
    default: break;
  }
}
static void okLong() {
  if (snap.calMode) return; int m = curMode();
  if (m == M_ITEM || m == M_VALUE) activateSetting(setCursor, true);
  else if (m == M_SELECT && selIcao) { followSel = !followSel; showToast(followSel ? "Following aircraft" : "Follow off"); }
}
static void okDouble() { if (snap.calMode) return; uint8_t m[4]; int n = modesFor(page, m); modeIdx = (modeIdx + 1) % n; }
static void pwrClick() {
  if (snap.calMode) { calCmd = 4; return; }
  if (page != P_MAP) { page = P_MAP; modeIdx = 0; }
  else if (selIcao) { selIcao = 0; followSel = false; showToast("Selection cleared"); }
  else { cfg.labels ^= 1; markCfg(); showToast(cfg.labels ? "Labels on" : "Labels off"); }
}
static void onPress(int bit, uint32_t now) {
  downT[bit] = now; lastRep[bit] = now;
  if (bit == 1 || bit == 3) {
    if (btnMask & 1) { pwrCombo = true; cfg.bright = clampi(cfg.bright + (bit == 1 ? 5 : -5), 5, 100); applyBrightness(); markCfg(); }
    else if (!snap.calMode) dirAction(bit == 1 ? 0 : 1);
  } else if (bit == 2) {
    if (okPending && now - okClickT < 280) { okPending = false; okSuppress = true; okDouble(); }
    okLongFired = false;
  } else if (bit == 0) pwrCombo = false;
}
static void onRelease(int bit, uint32_t now) {
  if (bit == 2) {
    if (okSuppress) { okSuppress = false; return; }
    if (okLongFired) return;
    okPending = true; okClickT = now;
  } else if (bit == 0) { if (!pwrCombo && now - downT[0] < 1200) pwrClick(); pwrCombo = false; }
}
static void handleButtons(uint32_t now) {
  BtnMsg m;
  while (xQueueReceive(btnQ, &m, 0)) {
    uint8_t ch = m.mask ^ btnMask; btnMask = m.mask;
    for (int b = 0; b < 4; b++) if (ch & (1 << b)) { if (m.mask & (1 << b)) onPress(b, now); else onRelease(b, now); }
  }
  for (int b = 1; b <= 3; b += 2) if ((btnMask & (1 << b)) && !(btnMask & 1) && !snap.calMode && now - downT[b] > 450 && now - lastRep[b] > 110) { lastRep[b] = now; dirAction(b == 1 ? 0 : 1); }
  if ((btnMask & 4) && !okLongFired && now - downT[2] > 700 && !okSuppress) { okLongFired = true; okLong(); }
  if (okPending && now - okClickT > 280) { okPending = false; okClick(); }
}

// ============================================================================
// SERIAL TERMINAL / BOOT / SHUTDOWN
// ============================================================================
static void printStatus() {
  Serial.printf("\n==== STATUS ====\nFix:%d Sats:%d/%d Lat:%.5f Lon:%.5f Alt:%.0fm Spd:%.1fkt\n", snap.fix, snap.satsUsed, snap.satsView, snap.lat, snap.lon, snap.altM, snap.spdKt);
  Serial.printf("Hdg:%.0f Pitch:%.1f Roll:%.1f G:%.2f  IMUcal:%d MAGcal:%d\n", gHeading, gPitch, gRoll, snap.gMag, cfg.accOk, cfg.magOk);
  Serial.printf("Batt:%dmV %d%% charge:%d  ADSB:%s %dpkt/s  tracked:%d  FPS:%.1f\n", snap.batMv, snap.batPct, snap.charge, snap.adsbOk ? "ok" : "none", snap.adsbRate, snap.nTracked, fps);
  for (int i = 0; i < MAX_AC; i++) if (snap.ac[i].active && (snap.ac[i].has & 1))
    Serial.printf("  #%d %06lX %-8s alt %d hdg %.0f spd %.0f\n", snap.ac[i].trackNo, (unsigned long)snap.ac[i].icao, snap.ac[i].callsign, (int)snap.ac[i].alt, snap.ac[i].hdg / 100.0f, snap.ac[i].spd / 10.0f);
}
static void serialCommands() {
  static char buf[48]; static uint8_t n = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (n) {
        buf[n] = 0; n = 0;
        if (!strcmp(buf, "cal imu") || !strcmp(buf, "cal accel")) calCmd = 1;
        else if (!strcmp(buf, "cal mag")) calCmd = 2;
        else if (!strcmp(buf, "cal ok") || !strcmp(buf, "ok")) calCmd = 3;
        else if (!strcmp(buf, "cal cancel") || !strcmp(buf, "cancel")) calCmd = 4;
        else if (!strcmp(buf, "cal reset")) calCmd = 5;
        else if (!strcmp(buf, "status")) printStatus();
        else if (!strcmp(buf, "shutdown")) sendPower("CMD:SHUTDOWN\n");
        else Serial.println("Commands: status | cal imu | cal mag | cal ok | cal cancel | cal reset | shutdown");
      }
    } else if (n < 47) buf[n++] = tolower(c);
  }
}
static char bootLines[14][40]; static uint16_t bootCols[14]; static int bootN = 0;
static void bootLog(const char *m, uint16_t c) {
  if (bootN < 14) { strncpy(bootLines[bootN], m, 39); bootLines[bootN][39] = 0; bootCols[bootN++] = c; }
  G->fillScreen(C_BG); txt(10, 10, "AVIONICS RADAR", C_CYAN, 2);
  for (int i = 0; i < bootN; i++) txt(10, 40 + i * 12, bootLines[i], bootCols[i]);
  G->flush(); Serial.println(m);
}
static void doShutdown() {
  G->fillScreen(C_BG); txtC(SW / 2, SH / 2 - 16, "SHUTTING DOWN", C_ORANGE, 2); txtC(SW / 2, SH / 2 + 10, "saving settings...", C_DIM);
  present();
  adsbSetCfg(8, 0);
  xSemaphoreTake(flushDone, portMAX_DELAY);
  cfgSave(); delay(600);
  for (int b = cfg.bright; b > 0; b -= 4) { float f = b / 100.0f; analogWrite(TFT_LED, (int)(f * f * 255)); delay(8); }
  analogWrite(TFT_LED, 0);
  bus->beginWrite(); bus->writeCommand(0x28); bus->writeCommand(0x10); bus->endWrite();
  for (;;) delay(1000);
}

// ============================================================================
// SETUP / LOOP
// ============================================================================
void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis(); while (!Serial && millis() - t0 < 1500) delay(10);
  pinMode(TFT_LED, OUTPUT); analogWrite(TFT_LED, 0);
  dataMux = xSemaphoreCreateMutex(); uartMux = xSemaphoreCreateMutex();
  flushReq = xSemaphoreCreateBinary(); flushDone = xSemaphoreCreateBinary(); xSemaphoreGive(flushDone);
  btnQ = xQueueCreate(32, sizeof(BtnMsg));
  cfgLoad();
  if (!initDisplay()) { Serial.println("Display/framebuffer init failed (enable PSRAM in Tools menu)"); for (;;) delay(1000); }
  applyOrientation(0); applyBrightness();
  bootLog("Display OK", C_GREEN);

  memset(&S, 0, sizeof(S));
  S.hasLast = cfg.hasLast; S.lastLat = cfg.lastLat; S.lastLon = cfg.lastLon;
  SerialGNSS.setRxBufferSize(1024); SerialGNSS.begin(GNSS_BAUD, SERIAL_8N1, GNSS_RX_PIN, GNSS_TX_PIN);
  SerialADSB.setRxBufferSize(4096); SerialADSB.begin(ADSB_BAUD, SERIAL_8N1, ADSB_RX_PIN, ADSB_TX_PIN);
  SerialPower.setRxBufferSize(512); SerialPower.begin(CH32_BAUD, SERIAL_8N1, CH32_RX_PIN, CH32_TX_PIN);
  bootLog("UARTs OK", C_GREEN);

  Wire.begin(I2C_SDA, I2C_SCL); Wire.setClock(400000);
  imuOk = (imu.beginI2C(0x68, Wire) == BMI2_OK) || (imu.beginI2C(0x69, Wire) == BMI2_OK);
  bootLog(imuOk ? "IMU BMI270 OK" : "IMU not found", imuOk ? C_GREEN : C_RED);
  magOk = mag.begin(Wire);
  if (magOk) { mag.softReset(); delay(20); mag.setFilterBandwidth(100); mag.setContinuousModeFrequency(100); mag.enableAutomaticSetReset(); mag.enableContinuousMode(); }
  bootLog(magOk ? "Compass MMC5983 OK" : "Compass not found", magOk ? C_GREEN : C_RED);

  analogSetPinAttenuation(BAT_PIN, ADC_11db);
  SD_MMC.setPins(SDMMC_CLK, SDMMC_CMD, SDMMC_D0, SDMMC_D1, SDMMC_D2, SDMMC_D3);
  bool sd = SD_MMC.begin("/sdcard", false, false);
  S.sdOk = sd; if (sd) S.sdMB = (uint32_t)(SD_MMC.cardSize() / (1024 * 1024));
  bootLog(sd ? "SD card OK" : "SD card FAILED", sd ? C_GREEN : C_RED);
  bool tilesRun = false;
  if (sd) {
    scanMapSets();
    int pick = 0; for (int i = 0; i < nMapSets; i++) if (!strcmp(mapDirs[i], cfg.mapSet)) pick = i;
    selectMapSet(pick);
    bool ok = tilesInit();
    tilesRun = ok && nSlots >= 8;
    TJpgDec.setJpgScale(tShift ? 2 : 1); TJpgDec.setSwapBytes(MAP_COLOR_SWAP); TJpgDec.setCallback(tileOut);
    char m[40];
    if (!mapOk) snprintf(m, sizeof(m), "No /maps tiles found");
    else if (!tilesRun) snprintf(m, sizeof(m), "Tile cache too small (PSRAM)");
    else snprintf(m, sizeof(m), "%d map set(s) z%d-%d, %d slots%s", nMapSets, zMinAvail, zMaxAvail, nSlots, tShift ? " HR/2" : "");
    bootLog(m, (mapOk && tilesRun) ? C_GREEN : C_YELLOW);
    if (!tilesRun) mapOk = false;
  }
  adsbConfigure();
  bootLog("Starting...", C_CYAN);

  xTaskCreatePinnedToCore(ioTask, "io", 8192, NULL, 2, NULL, 0);
  xTaskCreatePinnedToCore(flushTask, "flush", 4096, NULL, 2, NULL, 0);
  if (tilesRun) xTaskCreatePinnedToCore(tileTask, "tile", 10240, NULL, 1, NULL, 0);
  delay(300);
  mzoom = mzoomT = cfg.zoomManual;
}

void loop() {
  static uint32_t lastUs = micros(), fpsT = 0; static int fpsN = 0;
  uint32_t nowUs = micros(), now = millis();
  float dt = clampf((nowUs - lastUs) * 1e-6f, 0.001f, 0.1f); lastUs = nowUs;
  serialCommands();
  xSemaphoreTake(dataMux, portMAX_DELAY); memcpy(&snap, &S, sizeof(Snap)); xSemaphoreGive(dataMux);
  if (shutdownReq) doShutdown();
  handleButtons(now);
  if (saveReq && !cfgDirty) { cfgDirty = true; cfgDirtyAt = now - 1000; }
  if (cfgDirty && now - cfgDirtyAt > 2000) cfgSave();

  int want = orient;
  if (cfg.orientMode > 0) want = cfg.orientMode - 1;
  else if (page != P_INSTR && !snap.calMode) want = snap.orientAuto;
  if (want != orient) applyOrientation(want);

  computeAttitude(snap, dt);
  bool haveOwn = snap.fix || snap.hasLast;
  curRefLat = snap.fix ? snap.lat : (haveOwn ? snap.lastLat : mcLat);
  curRefLon = snap.fix ? snap.lon : (haveOwn ? snap.lastLon : (mcx0 / 256.0 * 360.0 - 180.0));
  computeDisp(snap, now, dt);
  if (selIcao) { bool found = false; for (int i = 0; i < ndac; i++) if (dac[i].a.icao == selIcao) found = true; if (!found) { selIcao = 0; followSel = false; if (page == P_DETAIL) { page = P_MAP; modeIdx = 0; } } }
  if (page == P_DETAIL && !selIcao) { page = P_MAP; modeIdx = 0; }
  if (selIcao != prevSel) { selFlashAt = now; prevSel = selIcao; }

  if (snap.calMode) drawCalScreen(snap);
  else switch (page) {
    case P_MAP: drawMapPage(snap, dt, now); break;
    case P_INSTR: drawInstrPage(snap); break;
    case P_TRAFFIC: drawTrafficPage(snap); break;
    case P_STATUS: drawStatusPage(snap, now); break;
    case P_DETAIL: drawDetailPage(snap, dt, now); break;
    default: drawSettingsPage(dt); break;
  }
  drawStatusBar(snap, now); drawNavBar(snap);
  present();
  fpsN++; if (now - fpsT >= 1000) { fps = fpsN * 1000.0f / (now - fpsT); fpsN = 0; fpsT = now; }
}
