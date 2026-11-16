// ============================================================================
//  types.h - all shared types/enums. Kept in a header so Arduino's auto
//  generated function prototypes can see them (fixes the compile errors).
// ============================================================================
#pragma once
#include <Arduino.h>
#include <Arduino_GFX_Library.h>

#define MAX_AC 40
#define CFG_MAGIC 0x52444152
#define CFG_VER   4

struct Config {
  uint32_t magic; uint16_t version; uint16_t pad0;
  uint8_t bright, orientMode, rotOffset, units, cards, labels, predict, autoZoom, btnInvert, biasTee, hasLast, accOk;
  float zoomManual;
  double lastLat, lastLon;
  int8_t axMap[3]; int8_t axSgn[3];
  float accBias[3], accScale[3], gyroBias[3];
  uint8_t magOk; uint8_t pad1[3];
  float magOff[3], magScale[3];
  char mapSet[20];
};

struct Aircraft {
  uint32_t icao; char callsign[9];
  int32_t lat, lon, alt;
  uint16_t hdg, spd; int16_t vrate; uint16_t squawk; uint8_t emerg; int16_t rssi;
  uint8_t has;            // 1 pos, 2 alt, 4 vel, 8 callsign
  uint8_t cat;            // (tc<<3)|ca from ADS-B identification message, 0 unknown
  uint32_t lastSeen, posMs, hdgMs; float turn;   // turn = deg/s
  uint16_t trackNo; bool active;
};

struct Snap {
  bool fix; double lat, lon; float altM, spdKt, course, hdop; uint8_t satsUsed, satsView;
  bool timeValid; uint32_t localEpoch, epochMs;
  bool hasLast; double lastLat, lastLon;
  uint16_t batMv; uint8_t batPct, charge; bool powerOk;
  float gMag; float up[3], mf[3], acc[3], gyr[3], mag[3];
  uint8_t orientAuto; bool imuOk, magOk;
  Aircraft ac[MAX_AC]; uint16_t nTracked; uint16_t adsbRate; bool adsbOk;
  uint8_t calMode, calStep, calState, calProgress; float magSpan[3]; char calMsg[44];
  bool sdOk; uint32_t sdMB;
};

struct BtnMsg { uint8_t mask; };

enum { CAL_IDLE = 0, CAL_WAIT, CAL_COLLECT, CAL_DONE, CAL_FAIL };
enum { TS_FREE = 0, TS_LOADING, TS_READY };
enum { P_MAP, P_INSTR, P_TRAFFIC, P_STATUS, P_SETTINGS, P_COUNT, P_DETAIL };
enum { M_PAGE, M_SELECT, M_ZOOM, M_BRIGHT, M_SCROLL, M_ITEM, M_VALUE };
enum { SI_BRIGHT, SI_ORIENT, SI_ROTOFF, SI_UNITS, SI_MAPTYPE, SI_CARDS, SI_LABELS, SI_PREDICT, SI_AUTOZOOM, SI_BTNINV, SI_BIAS, SI_CAL_IMU, SI_CAL_MAG, SI_CAL_RESET, SI_CLR_POS, SI_SHUTDOWN, SI_COUNT };

struct TileSlot { volatile int8_t state; int8_t z; uint8_t set; int32_t x, y; volatile uint32_t used; uint16_t *px; };
struct TileKey { int8_t z; uint8_t set; int32_t x, y; };
struct TileRef { uint16_t *px; uint8_t k; int16_t subX, subY; };
struct Asset { volatile uint8_t state; char key[8]; uint16_t *px; uint16_t w, h; int stride, maxh; };

// Display-time aircraft state (dead-reckoned / interpolated)
struct DispAc { Aircraft a; double lat, lon; float alt, hdg, dist, age; bool stale; };
struct Card { bool used, leaving; uint32_t icao; DispAc d; float x, y, tx, ty; int rank; };
struct Ord { int di; float dist; };
struct StatRow { char l[8]; char v[28]; uint16_t c; };

// Thin framebuffer wrapper: bounds-checked, resizable by re-creating (no memory owned)
class FBCanvas : public Arduino_GFX {
public:
  uint16_t *fb; Arduino_G *out; int16_t cw, ch;
  FBCanvas(int16_t w, int16_t h, uint16_t *buf, Arduino_G *o) : Arduino_GFX(w, h), fb(buf), out(o), cw(w), ch(h) {}
  bool begin(int32_t speed) { (void)speed; return true; }
  void writePixelPreclipped(int16_t x, int16_t y, uint16_t c) {
    if ((uint16_t)x < (uint16_t)cw && (uint16_t)y < (uint16_t)ch) fb[y * cw + x] = c;
  }
  void writeFillRectPreclipped(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t c) {
    if (x < 0) { w += x; x = 0; } if (y < 0) { h += y; y = 0; }
    if (x + w > cw) w = cw - x; if (y + h > ch) h = ch - y;
    if (w <= 0 || h <= 0) return;
    for (int j = 0; j < h; j++) { uint16_t *p = fb + (y + j) * cw + x; for (int i = 0; i < w; i++) *p++ = c; }
  }
  void writeFastVLine(int16_t x, int16_t y, int16_t h, uint16_t c) { writeFillRectPreclipped(x, y, 1, h, c); }
  void writeFastHLine(int16_t x, int16_t y, int16_t w, uint16_t c) { writeFillRectPreclipped(x, y, w, 1, c); }
  void flush() { out->draw16bitRGBBitmap(0, 0, fb, cw, ch); }
};