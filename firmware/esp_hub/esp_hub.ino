// EspHub OS — firmware for Waveshare ESP32-S3-Touch-AMOLED-1.75(-G)
//
// * Watch face that works without Wi-Fi (time kept by the PCF85063 RTC)
// * Gear-style app ring, curved lists, touch gestures, animated transitions
// * "Liquid glass" panels, procedural wallpapers
// * Power saving: dim + screen off, always-on display, low CPU clock while off
// * Updates itself from GitHub Releases (staged on microSD), web page with live screen
// * Boot guard: a firmware that keeps crashing at start rolls back to the previous one
//
// Libraries: GFX Library for Arduino, U8g2, WiFiManager (tzapu), ArduinoJson
// Board: ESP32S3 Dev Module, Flash 16MB, "16M Flash (3MB APP/9.9MB FATFS)", PSRAM OPI, USB CDC On Boot

#include <U8g2lib.h>
#include <Arduino_GFX_Library.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <WiFiManager.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <Update.h>
#include <SD_MMC.h>
#include <time.h>
#include <sys/time.h>
#include <esp_sntp.h>
#include <esp_wifi.h>
#include <WebServer.h>
#include <ArduinoOTA.h>
#include <ESPmDNS.h>
#include <HTTPClient.h>
#include <esp_ota_ops.h>
#include <driver/spi_master.h>

// ===== configuration =====
#if __has_include("build_config.h")
#include "build_config.h"
#endif
#ifndef OTA_PASS
#define OTA_PASS "esphub"
#endif
#ifndef UPDATE_BASE
#define UPDATE_BASE ""
#endif
#define FW_VERSION "2.3.1"
#define DBG(m) do { Serial.printf("[boot %lu] %s\n", (unsigned long)millis(), m); Serial.flush(); } while (0)
#define TZ_STR "EET-2EEST,M3.5.0/3,M10.5.0/4"

// ---------- pins / addresses ----------
#define LCD_CS 12
#define LCD_SCLK 38
#define LCD_D0 4
#define LCD_D1 5
#define LCD_D2 6
#define LCD_D3 7
#define LCD_RST 39
#define I2C_SDA 15
#define I2C_SCL 14
#define SD_CLK 2
#define SD_CMD 1
#define SD_D0 3
#define BOOT_BTN 0
#define TP_INT 11
#define TP_RST 40
#define TP_ADDR 0x5A
#define RTC_ADDR 0x51
#define IMU_ADDR 0x6B
#define PMU_ADDR 0x34
#define EXP_ADDR 0x20

#define W 466
#define H 466
#define CX 233
#define CY 233
#define NPIX (W * H)

#define RGB565(r, g, b) ((uint16_t)(((((int)(r)) & 0xF8) << 8) | ((((int)(g)) & 0xFC) << 3) | (((int)(b)) >> 3)))
#define C_TEXT RGB565(240, 242, 248)
#define C_DIM RGB565(140, 146, 165)
#define C_FAINT RGB565(60, 64, 80)
#define C_ACCENT RGB565(70, 225, 200)
#define C_WARN RGB565(255, 95, 80)
#define C_GOOD RGB565(90, 230, 120)
#define C_FLOOR RGB565(12, 14, 30)
#define C_WALL RGB565(90, 170, 255)
#define C_GOAL RGB565(0, 200, 120)
#define C_GOAL2 RGB565(0, 120, 80)

#define F_SMALL u8g2_font_9x15_t_cyrillic
#define F_BODY u8g2_font_10x20_t_cyrillic
#define F_TITLE u8g2_font_inr24_t_cyrillic
#define F_TIME u8g2_font_logisoso92_tn
#define F_AOD u8g2_font_logisoso62_tn
#define F_NUM u8g2_font_logisoso50_tn
#define F_NUM2 u8g2_font_logisoso28_tn

#define NAPPS 8
#define ICON_D 84
#define ICON_CX 42
#define ICON_CY 40
#define ICON_R 33

// ======================================================================
// Types (kept above the first function: Arduino puts its prototypes there)
// ======================================================================
struct Cell { int8_t r, j; };
struct Blob { float x, y, r, cr, cg, cb; };
struct AppDef { const char *key; const char *name; uint16_t c1, c2; };
struct Battery { bool present = false, charging = false, usb = false; int pct = -1, mv = 0; };
struct Msg { String text, from; time_t at = 0; };
struct Settings {
  uint8_t bright = 180;
  uint16_t timeout = 15;
  bool aod = false;
  uint8_t face = 0;
  bool wifi = true;
  bool saver = false;
  bool anim = true;
  uint8_t wallId = 0;
  bool tswap = false, tfx = false, tfy = false;
  bool autorot = true;
};
enum TransType { TR_NONE, TR_SLIDE_L, TR_SLIDE_R, TR_SLIDE_D, TR_SLIDE_U, TR_ZOOM_IN, TR_ZOOM_OUT, TR_FADE };
struct Trans { bool active = false; uint8_t type = TR_NONE; uint32_t t0 = 0, dur = 260; int px = CX, py = CY; };
struct Sim { bool active = false; uint32_t t0 = 0, dur = 0, hold = 0; int x0 = 0, y0 = 0, x1 = 0, y1 = 0; };
struct Gest {
  bool down = false, moved = false, longDone = false, edge = false, ignore = false;
  int x0 = 0, y0 = 0, x = 0, y = 0, lx = 0, ly = 0;
  uint32_t t0 = 0, lt = 0;
  float vx = 0, vy = 0;
};
struct TSample { bool p; int16_t x, y; uint32_t t; };
struct TimerState { int setMin = 5; bool running = false, done = false; uint32_t endAt = 0, remain = 0; };

// small pixel helpers (static members: no prototypes needed)
struct Px {
  static inline uint16_t mix(uint16_t fg, uint16_t bg, int a) {
    if (a >= 32) return fg;
    if (a <= 0) return bg;
    uint32_t f = (fg | ((uint32_t)fg << 16)) & 0x07E0F81FUL;
    uint32_t b = (bg | ((uint32_t)bg << 16)) & 0x07E0F81FUL;
    uint32_t r = ((f * (uint32_t)a + b * (uint32_t)(32 - a)) >> 5) & 0x07E0F81FUL;
    return (uint16_t)(r | (r >> 16));
  }
  static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
  static inline int imin(int a, int b) { return a < b ? a : b; }
  static inline int imax(int a, int b) { return a > b ? a : b; }
  static inline float ease(float t) {
    t = clampf(t, 0, 1);
    float u = 1 - t;
    return 1 - u * u * u;
  }
};

// canvas whose framebuffer can be swapped (double buffering)
class FastCanvas : public Arduino_Canvas {
 public:
  FastCanvas(int16_t w, int16_t h, Arduino_G *o) : Arduino_Canvas(w, h, o) {}
  void setFB(uint16_t *p) { _framebuffer = p; }
};

class Screen {
 public:
  virtual ~Screen() {}
  virtual const char *name() { return "?"; }
  virtual void enter() {}
  virtual void resume() {}
  virtual void leave() {}
  virtual void draw() {}
  virtual bool tick(uint32_t now) { return false; }
  virtual void onDown(int x, int y) {}
  virtual void onDrag(int x, int y, int dx, int dy) {}
  virtual void onUp(int x, int y, int dx, int dy, float vx, float vy, bool tap);
  virtual void onLong(int x, int y) {}
  virtual bool backByEdge() { return true; }
  virtual bool animated() { return true; }
  virtual bool keepAwake() { return false; }
  virtual bool handlesBoot() { return false; }
  virtual int brightOverride() { return -1; }
  virtual bool lockOrient() { return false; }
};

// ======================================================================
// Globals
// ======================================================================
Arduino_DataBus *bus = new Arduino_ESP32QSPI(LCD_CS, LCD_SCLK, LCD_D0, LCD_D1, LCD_D2, LCD_D3);
Arduino_CO5300 *panel = new Arduino_CO5300(bus, LCD_RST, 0, W, H, 6, 0, 0, 0);
FastCanvas *gfx = new FastCanvas(W, H, panel);
uint16_t *bufA, *bufB, *shown;
SemaphoreHandle_t panelMux;
SemaphoreHandle_t i2cMux = nullptr;
volatile float dispAng = 0;  // radians: the UI is turned by this angle on the glass so it stays upright
TaskHandle_t flushTaskH;
volatile bool flushBusy = false;
uint16_t *volatile flushSrc = nullptr;

uint16_t *fb, *bg, *wall, *wallBlur, *dimBg, *snap, *nbuf, *iconSpr;
#define NCACHE 8
enum CacheId { CA_FACE, CA_HUB, CA_LIST, CA_PICKER, CA_SW, CA_TIMER, CA_LEVEL, CA_MSG };
uint16_t *caches[NCACHE];
uint32_t cacheKey[NCACHE];
uint32_t bufTag[2] = {0, 0}, drawTag = 0;
bool flushBE = false;
uint16_t *beBuf = nullptr;
uint8_t *iconA, *wallMask;

Preferences prefs;
WebServer web(80);
WiFiManager wm;
Settings cfg;
Battery bat;
TimerState tmr;
String devId, devName, apName;
bool sdOk = false, dirty = true, screenOn = true, tpOk = false, rtcOk = false;
bool wifiBroken = false, portalActive = false, otaStarted = false, sntpStarted = false, rtcSyncPending = false;
uint32_t lastInput = 0, portalStart = 0;
int curBright = 0;

Screen *stackS[8];
uint8_t stackT[8];
int16_t stackPX[8], stackPY[8];
int depth = 0;
Trans tr;
Sim sim;
Gest gs;
uint32_t wallGen = 1;
Msg msgs[10];
int msgCount = 0;
uint32_t frames = 0, fps = 0, flushUs = 0, drawUs = 0;
String updMsg = "ще не перевіряли";
bool updNow = false, updForce = false, webOtaOk = false;

const AppDef APPS[NAPPS] = {
  {"settings", "Налаштування", RGB565(150, 160, 185), RGB565(55, 62, 82)},
  {"maze", "Лабіринт", RGB565(80, 160, 255), RGB565(30, 70, 200)},
  {"level", "Рівень", RGB565(90, 225, 150), RGB565(20, 140, 80)},
  {"stopwatch", "Секундомір", RGB565(255, 175, 70), RGB565(215, 85, 30)},
  {"timer", "Таймер", RGB565(195, 120, 255), RGB565(110, 50, 210)},
  {"light", "Ліхтарик", RGB565(255, 222, 90), RGB565(225, 150, 20)},
  {"messages", "Повідомлення", RGB565(70, 225, 225), RGB565(20, 135, 170)},
  {"about", "Про пристрій", RGB565(255, 120, 160), RGB565(195, 45, 100)},
};
const char *WALL_NAMES[4] = {"Аврора", "Захід", "Океан", "Чорний"};
const char *DAYS[7] = {"Нд", "Пн", "Вт", "Ср", "Чт", "Пт", "Сб"};
const char *MONTHS[12] = {"січ", "лют", "бер", "кві", "тра", "чер", "лип", "сер", "вер", "жов", "лис", "гру"};

Screen *appScr[NAPPS];
Screen *scrFace, *scrHub, *scrQuick, *scrMsgView, *scrPicker, *scrWifi, *scrAbout;

// ======================================================================
// Boot guard: 4 quick restarts in a row -> boot the previous firmware
// ======================================================================
void bootGuardBegin() {
  Preferences g;
  g.begin("guard", false);
  int n = g.getInt("n", 0) + 1;
  if (n >= 4) {
    g.putInt("n", 0);
    g.putString("bad", FW_VERSION);
    g.end();
    const esp_partition_t *other = esp_ota_get_next_update_partition(NULL);
    if (other && esp_ota_set_boot_partition(other) == ESP_OK) ESP.restart();
    return;
  }
  g.putInt("n", n);
  g.end();
}
void bootGuardTick() {
  static bool done = false;
  if (done || millis() < 30000) return;
  done = true;
  Preferences g;
  g.begin("guard", false);
  g.putInt("n", 0);
  g.end();
}
String badVersion() {
  Preferences g;
  g.begin("guard", true);
  String b = g.getString("bad", "");
  g.end();
  return b;
}

// ======================================================================
// I2C, battery, buttons, RTC
// ======================================================================
// the I2C bus is shared by the main loop and the touch task: one user at a time
void i2cLock() {
  if (i2cMux) xSemaphoreTake(i2cMux, portMAX_DELAY);
}
void i2cUnlock() {
  if (i2cMux) xSemaphoreGive(i2cMux);
}
bool i2cReadRaw(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint16_t)addr, (size_t)n) != n) return false;
  for (int i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}
bool i2cRead(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n) {
  i2cLock();
  bool ok = i2cReadRaw(addr, reg, buf, n);
  i2cUnlock();
  return ok;
}
void i2cWrite(uint8_t addr, uint8_t reg, uint8_t v) {
  i2cLock();
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(v);
  Wire.endTransmission();
  i2cUnlock();
}
bool i2cProbe(uint8_t addr) {
  i2cLock();
  Wire.beginTransmission(addr);
  bool ok = Wire.endTransmission() == 0;
  i2cUnlock();
  return ok;
}

void pmuInit() {
  uint8_t v;
  if (i2cRead(PMU_ADDR, 0x30, &v, 1)) i2cWrite(PMU_ADDR, 0x30, v | 0x01);
}
void pmuRead() {
  uint8_t s0, s1, hi, lo, pct;
  if (!i2cRead(PMU_ADDR, 0x00, &s0, 1) || !i2cRead(PMU_ADDR, 0x01, &s1, 1)) return;
  bat.present = s0 & 0x08;
  bat.usb = s0 & 0x20;
  bat.charging = ((s1 >> 5) & 0x03) == 0x01;
  if (i2cRead(PMU_ADDR, 0x34, &hi, 1) && i2cRead(PMU_ADDR, 0x35, &lo, 1)) bat.mv = ((hi & 0x3F) << 8) | lo;
  if (bat.present && i2cRead(PMU_ADDR, 0xA4, &pct, 1) && pct <= 100) bat.pct = pct;
  else bat.pct = -1;
}

bool pwrPressed() {
  uint8_t v;
  return i2cRead(EXP_ADDR, 0x00, &v, 1) && (v & 0x10);
}

int bcd2i(uint8_t v) { return (v >> 4) * 10 + (v & 0x0F); }
uint8_t i2bcd(int v) { return ((v / 10) << 4) | (v % 10); }
time_t epochFrom(int y, int m, int d, int hh, int mm, int ss) {
  y -= m <= 2;
  long era = (y >= 0 ? y : y - 399) / 400;
  unsigned yoe = (unsigned)(y - era * 400);
  unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  long days = era * 146097 + (long)doe - 719468;
  return (time_t)days * 86400 + hh * 3600 + mm * 60 + ss;
}
bool rtcRead(time_t &out) {
  uint8_t b[7];
  if (!i2cRead(RTC_ADDR, 0x04, b, 7)) return false;
  if (b[0] & 0x80) return false;  // oscillator stopped: time not valid
  out = epochFrom(2000 + bcd2i(b[6]), bcd2i(b[5] & 0x1F), bcd2i(b[3] & 0x3F), bcd2i(b[2] & 0x3F), bcd2i(b[1] & 0x7F), bcd2i(b[0] & 0x7F));
  return true;
}
void rtcWrite(time_t t) {
  if (!rtcOk) return;
  struct tm u;
  gmtime_r(&t, &u);
  i2cLock();
  Wire.beginTransmission(RTC_ADDR);
  Wire.write(0x04);
  Wire.write(i2bcd(u.tm_sec));
  Wire.write(i2bcd(u.tm_min));
  Wire.write(i2bcd(u.tm_hour));
  Wire.write(i2bcd(u.tm_mday));
  Wire.write(u.tm_wday);
  Wire.write(i2bcd(u.tm_mon + 1));
  Wire.write(i2bcd(u.tm_year - 100));
  Wire.endTransmission();
  i2cUnlock();
}
void rtcBoot() {
  rtcOk = i2cProbe(RTC_ADDR);
  time_t t;
  if (rtcOk && rtcRead(t) && t > 1700000000) {
    struct timeval tv = {t, 0};
    settimeofday(&tv, nullptr);
  }
}
void onTimeSync(struct timeval *tv) { rtcSyncPending = true; }
void setClock(time_t t) {
  struct timeval tv = {t, 0};
  settimeofday(&tv, nullptr);
  rtcWrite(t);
  dirty = true;
}
bool getNow(struct tm &t) {
  time_t n = time(nullptr);
  localtime_r(&n, &t);
  return n > 1700000000;
}

// ======================================================================
// Touch (CST9217)
// ======================================================================
int tpX = 0, tpY = 0, tpRawX = -1, tpRawY = -1;
bool tpDown = false;
uint32_t tpLastValid = 0;

void touchInit() {
  pinMode(TP_INT, INPUT_PULLUP);
  pinMode(TP_RST, OUTPUT);
  digitalWrite(TP_RST, LOW);
  delay(10);
  digitalWrite(TP_RST, HIGH);
  delay(80);
  tpOk = i2cProbe(TP_ADDR);
}
bool touchStale(int &x, int &y) {
  if (tpDown && millis() - tpLastValid < 400) {
    x = tpX;
    y = tpY;
    return true;
  }
  tpDown = false;
  return false;
}
bool touchReadHW(int &x, int &y) {
  uint8_t b[10];
  i2cLock();
  bool rd = false;
  Wire.beginTransmission(TP_ADDR);
  Wire.write(0xD0);
  Wire.write(0x00);
  if (Wire.endTransmission(false) == 0 && Wire.requestFrom((uint16_t)TP_ADDR, (size_t)10) == 10) {
    for (int i = 0; i < 10; i++) b[i] = Wire.read();
    Wire.beginTransmission(TP_ADDR);
    Wire.write(0xD0);
    Wire.write(0x00);
    Wire.write(0xAB);
    Wire.endTransmission();
    rd = true;
  }
  i2cUnlock();
  if (!rd) return touchStale(x, y);
  if (b[6] != 0xAB || b[0] == 0xAB || b[0] == 0x00) return touchStale(x, y);
  tpLastValid = millis();
  int n = b[5] & 0x7F;
  if (n == 0 || (b[0] & 0x0F) != 0x06) {
    tpDown = false;
    return false;
  }
  int rx = (b[1] << 4) | (b[3] >> 4), ry = (b[2] << 4) | (b[3] & 0x0F);
  tpRawX = rx;
  tpRawY = ry;
  if (cfg.tswap) { int t = rx; rx = ry; ry = t; }
  if (cfg.tfx) rx = W - 1 - rx;
  if (cfg.tfy) ry = H - 1 - ry;
  float a = dispAng;
  if (a != 0) {
    float c = cosf(a), sn = sinf(a), dx = rx + 0.5f - CX, dy = ry + 0.5f - CY;
    rx = (int)(CX + c * dx + sn * dy);
    ry = (int)(CY - sn * dx + c * dy);
  }
  tpX = x = Px::imin(W - 1, Px::imax(0, rx));
  tpY = y = Px::imin(H - 1, Px::imax(0, ry));
  tpDown = true;
  return true;
}
TSample tq[64];
volatile int tqHead = 0, tqTail = 0;
portMUX_TYPE tqMux = portMUX_INITIALIZER_UNLOCKED;
void touchTask(void *arg) {
  bool lastP = false;
  int lx = -1, ly = -1;
  for (;;) {
    int x = 0, y = 0;
    bool p = tpOk ? touchReadHW(x, y) : false;
    if (p != lastP || (p && (x != lx || y != ly))) {
      portENTER_CRITICAL(&tqMux);
      int n = (tqHead + 1) % 64;
      if (n != tqTail) {
        tq[tqHead].p = p; tq[tqHead].x = x; tq[tqHead].y = y; tq[tqHead].t = millis();
        tqHead = n;
      }
      portEXIT_CRITICAL(&tqMux);
      lastP = p; lx = x; ly = y;
    }
    vTaskDelay(pdMS_TO_TICKS(screenOn ? 10 : 60));
  }
}
bool touchPop(TSample &o) {
  bool ok = false;
  portENTER_CRITICAL(&tqMux);
  if (tqTail != tqHead) {
    o = tq[tqTail];
    tqTail = (tqTail + 1) % 64;
    ok = true;
  }
  portEXIT_CRITICAL(&tqMux);
  return ok;
}
bool touchSample(int &x, int &y) {
  if (sim.active) {
    if (!sim.t0) sim.t0 = millis();
    uint32_t e = millis() - sim.t0;
    if (e <= sim.dur + sim.hold) {
      float k = sim.dur ? fminf(1.0f, e / (float)sim.dur) : 1.0f;
      x = sim.x0 + (int)((sim.x1 - sim.x0) * k);
      y = sim.y0 + (int)((sim.y1 - sim.y0) * k);
      return true;
    }
    sim.active = false;
    return false;
  }
  return false;
}
void simStart(int x0, int y0, int x1, int y1, uint32_t dur, uint32_t hold) {
  sim.x0 = x0; sim.y0 = y0; sim.x1 = x1; sim.y1 = y1;
  sim.dur = dur; sim.hold = hold;
  sim.t0 = 0;
  sim.active = true;
}

// ======================================================================
// Drawing primitives (anti-aliased, straight into the framebuffer)
// ======================================================================
int textW(const char *s, const uint8_t *font) {
  gfx->setFont(font);
  gfx->setTextSize(1);
  int16_t x1, y1;
  uint16_t w, h;
  gfx->getTextBounds(s, 0, 100, &x1, &y1, &w, &h);
  return w;
}
void textAt(const char *s, int x, int y, const uint8_t *font, uint16_t col, int align) {
  int w = textW(s, font);
  if (align == 1) x -= w / 2;
  else if (align == 2) x -= w;
  gfx->setTextColor(col);
  gfx->setCursor(x, y);
  gfx->print(s);
}
void textC(const char *s, int y, const uint8_t *font, uint16_t col) { textAt(s, CX, y, font, col, 1); }

void fillCircleAA(float cx, float cy, float r, uint16_t c, int alpha) {
  if (r <= 0) return;
  int x0 = Px::imax(0, (int)floorf(cx - r - 1)), x1 = Px::imin(W - 1, (int)ceilf(cx + r + 1));
  int y0 = Px::imax(0, (int)floorf(cy - r - 1)), y1 = Px::imin(H - 1, (int)ceilf(cy + r + 1));
  float ri = r - 0.75f, ri2 = ri > 0 ? ri * ri : 0, ro = r + 0.75f, ro2 = ro * ro;
  for (int y = y0; y <= y1; y++) {
    float dy = y + 0.5f - cy, dy2 = dy * dy;
    uint16_t *row = fb + y * W;
    for (int x = x0; x <= x1; x++) {
      float dx = x + 0.5f - cx, d2 = dx * dx + dy2;
      if (d2 >= ro2) continue;
      int a = alpha;
      if (d2 > ri2) a = (int)(Px::clampf(r + 0.5f - sqrtf(d2), 0, 1) * alpha + 0.5f);
      row[x] = Px::mix(c, row[x], a);
    }
  }
}

// ring / arc. Angles in degrees, 0 = 12 o'clock, clockwise.
void arcCore(float cx, float cy, float r, float th, float a0, float sweep, uint16_t c, int alpha, bool full) {
  float ro = r + th / 2 + 1, ri = r - th / 2 - 1;
  if (ri < 0) ri = 0;
  float ro2 = ro * ro, ri2 = ri * ri;
  int x0 = Px::imax(0, (int)floorf(cx - ro)), x1 = Px::imin(W - 1, (int)ceilf(cx + ro));
  int y0 = Px::imax(0, (int)floorf(cy - ro)), y1 = Px::imin(H - 1, (int)ceilf(cy + ro));
  for (int y = y0; y <= y1; y++) {
    float dy = y + 0.5f - cy, dy2 = dy * dy;
    int xa = x1 + 1, xb = x1 + 1;
    if (dy2 < ri2) {
      float xi = sqrtf(ri2 - dy2);
      xa = (int)(cx - xi) + 1;
      xb = (int)(cx + xi) - 1;
    }
    uint16_t *row = fb + y * W;
    for (int x = x0; x <= x1; x++) {
      if (x >= xa && x < xb) x = xb;
      float dx = x + 0.5f - cx, d2 = dx * dx + dy2;
      if (d2 >= ro2 || d2 <= ri2) continue;
      float d = fabsf(sqrtf(d2) - r) - th / 2;
      if (d >= 0.5f) continue;
      if (!full) {
        float ang = atan2f(dx, -dy) * RAD_TO_DEG;
        float rel = ang - a0;
        rel -= 360.0f * floorf(rel / 360.0f);
        if (rel > sweep) continue;
      }
      row[x] = Px::mix(c, row[x], (int)(Px::clampf(0.5f - d, 0, 1) * alpha + 0.5f));
    }
  }
}
void ringAA(float cx, float cy, float r, float th, uint16_t c, int alpha) { arcCore(cx, cy, r, th, 0, 360, c, alpha, true); }
void arcAA(float cx, float cy, float r, float th, float a0, float a1, uint16_t c, int alpha) {
  float sweep = a1 - a0;
  if (sweep <= 0) return;
  if (sweep >= 360) { ringAA(cx, cy, r, th, c, alpha); return; }
  arcCore(cx, cy, r, th, a0, sweep, c, alpha, false);
  float s0 = a0 * DEG_TO_RAD, s1 = a1 * DEG_TO_RAD;
  fillCircleAA(cx + sinf(s0) * r, cy - cosf(s0) * r, th / 2, c, alpha);
  fillCircleAA(cx + sinf(s1) * r, cy - cosf(s1) * r, th / 2, c, alpha);
}

void lineAA(float ax, float ay, float bx, float by, float w, uint16_t c, int alpha) {
  float hw = w / 2, lim = (hw + 0.5f) * (hw + 0.5f);
  int x0 = Px::imax(0, (int)floorf(fminf(ax, bx) - hw - 1)), x1 = Px::imin(W - 1, (int)ceilf(fmaxf(ax, bx) + hw + 1));
  int y0 = Px::imax(0, (int)floorf(fminf(ay, by) - hw - 1)), y1 = Px::imin(H - 1, (int)ceilf(fmaxf(ay, by) + hw + 1));
  float ex = bx - ax, ey = by - ay, L2 = ex * ex + ey * ey;
  if (L2 < 1e-4f) L2 = 1e-4f;
  for (int y = y0; y <= y1; y++) {
    uint16_t *row = fb + y * W;
    float py = y + 0.5f - ay;
    for (int x = x0; x <= x1; x++) {
      float px = x + 0.5f - ax;
      float t = Px::clampf((px * ex + py * ey) / L2, 0, 1);
      float dx = px - ex * t, dy = py - ey * t, d2 = dx * dx + dy * dy;
      if (d2 >= lim) continue;
      float d = sqrtf(d2) - hw;
      row[x] = Px::mix(c, row[x], (int)(Px::clampf(0.5f - d, 0, 1) * alpha + 0.5f));
    }
  }
}

float sdRRect(float px, float py, float hw, float hh, float r) {
  float qx = fabsf(px) - (hw - r), qy = fabsf(py) - (hh - r);
  float ox = fmaxf(qx, 0), oy = fmaxf(qy, 0);
  return sqrtf(ox * ox + oy * oy) + fminf(fmaxf(qx, qy), 0) - r;
}
void rrectCore(float cx, float cy, float hw, float hh, float r, float th, uint16_t c, int alpha) {
  int x0 = Px::imax(0, (int)floorf(cx - hw - 1)), x1 = Px::imin(W - 1, (int)ceilf(cx + hw + 1));
  int y0 = Px::imax(0, (int)floorf(cy - hh - 1)), y1 = Px::imin(H - 1, (int)ceilf(cy + hh + 1));
  for (int y = y0; y <= y1; y++) {
    uint16_t *row = fb + y * W;
    for (int x = x0; x <= x1; x++) {
      float d = sdRRect(x + 0.5f - cx, y + 0.5f - cy, hw, hh, r);
      if (th > 0) d = fabsf(d + th / 2) - th / 2;
      if (d >= 0.5f) continue;
      row[x] = Px::mix(c, row[x], (int)(Px::clampf(0.5f - d, 0, 1) * alpha + 0.5f));
    }
  }
}
void rrectAA(float cx, float cy, float hw, float hh, float r, uint16_t c, int alpha) { rrectCore(cx, cy, hw, hh, r, 0, c, alpha); }
void rrectStrokeAA(float cx, float cy, float hw, float hh, float r, float th, uint16_t c, int alpha) { rrectCore(cx, cy, hw, hh, r, th, c, alpha); }

// "Liquid glass": frosted, refracting panel over the wallpaper with a lit rim and a soft shadow
void glass(float cx, float cy, float hw, float hh, float r, uint16_t tint, int tintA) {
  const float BAND = 14, REFR = 20, SH = 9;
  int x0 = Px::imax(0, (int)floorf(cx - hw - SH)), x1 = Px::imin(W - 1, (int)ceilf(cx + hw + SH));
  int y0 = Px::imax(0, (int)floorf(cy - hh - SH)), y1 = Px::imin(H - 1, (int)ceilf(cy + hh + SH));
  for (int y = y0; y <= y1; y++) {
    float py = y + 0.5f - cy;
    uint16_t *row = fb + y * W;
    for (int x = x0; x <= x1; x++) {
      float px = x + 0.5f - cx;
      float qx = fabsf(px) - (hw - r), qy = fabsf(py) - (hh - r), d, nx, ny;
      if (qx > 0 && qy > 0) {
        float L = sqrtf(qx * qx + qy * qy);
        d = L - r;
        nx = qx / L;
        ny = qy / L;
      } else if (qx > qy) {
        d = qx - r; nx = 1; ny = 0;
      } else {
        d = qy - r; nx = 0; ny = 1;
      }
      if (d >= 0.5f) {
        if (d < SH) {
          float s = 1 - d / SH;
          row[x] = Px::mix(0, row[x], (int)(s * s * 9));
        }
        continue;
      }
      if (px < 0) nx = -nx;
      if (py < 0) ny = -ny;
      float depth = -d;
      float k = depth < BAND ? 1 - depth / BAND : 0;
      k *= k;
      int sx = Px::imin(W - 1, Px::imax(0, x + (int)(nx * k * REFR)));
      int sy = Px::imin(H - 1, Px::imax(0, y + (int)(ny * k * REFR)));
      uint16_t c = wallBlur[sy * W + sx];
      if (tintA) c = Px::mix(tint, c, tintA);
      c = Px::mix(0xFFFF, c, 3);
      float dot = -(nx * 0.55f + ny * 0.83f);
      float e = depth < 5 ? 1 - depth / 5 : 0;
      float hl = e * e * (dot > 0 ? 0.25f + 0.75f * dot : -0.3f * dot) * 0.8f;
      if (depth < 1.5f) hl += (1 - depth / 1.5f) * (0.3f + 0.5f * fabsf(dot));
      if (hl > 0.01f) c = Px::mix(0xFFFF, c, (int)(fminf(hl, 1) * 28));
      if (d > -0.5f) c = Px::mix(c, row[x], (int)((0.5f - d) * 32));
      row[x] = c;
    }
  }
}

// ======================================================================
// Wallpapers, icons
// ======================================================================
uint16_t packRGB(float r, float g, float b, float dth) {
  int R = (int)(r * 255 + dth * 8), G = (int)(g * 255 + dth * 4), B = (int)(b * 255 + dth * 8);
  R = Px::imin(255, Px::imax(0, R));
  G = Px::imin(255, Px::imax(0, G));
  B = Px::imin(255, Px::imax(0, B));
  return RGB565(R, G, B);
}

void makeWallpaper(int id) {
  static const Blob P[3][4] = {
    {{110, 130, 200, 0.00f, 0.45f, 0.42f}, {370, 340, 220, 0.38f, 0.12f, 0.62f}, {390, 100, 150, 0.06f, 0.22f, 0.65f}, {80, 380, 140, 0.50f, 0.08f, 0.32f}},
    {{120, 120, 210, 0.70f, 0.28f, 0.05f}, {360, 350, 230, 0.55f, 0.05f, 0.35f}, {380, 110, 150, 0.70f, 0.45f, 0.10f}, {100, 380, 150, 0.25f, 0.05f, 0.45f}},
    {{130, 140, 220, 0.00f, 0.35f, 0.60f}, {360, 330, 230, 0.00f, 0.50f, 0.45f}, {380, 90, 150, 0.10f, 0.20f, 0.70f}, {90, 380, 150, 0.00f, 0.40f, 0.30f}},
  };
  static const float BASE[3][3] = {{0.015f, 0.02f, 0.05f}, {0.03f, 0.01f, 0.03f}, {0.0f, 0.02f, 0.04f}};
  static const uint8_t bay[16] = {0, 8, 2, 10, 12, 4, 14, 6, 3, 11, 1, 9, 15, 7, 13, 5};
  wallGen++;
  if (id < 0 || id > 2) {
    for (int i = 0; i < NPIX; i++) {
      wall[i] = 0;
      wallBlur[i] = RGB565(22, 24, 30);
      dimBg[i] = 0;
    }
    return;
  }
  const Blob *B = P[id];
  float inv[4], invB[4];
  for (int k = 0; k < 4; k++) {
    inv[k] = 1.0f / (B[k].r * B[k].r);
    invB[k] = 1.0f / (B[k].r * B[k].r * 1.7f);
  }
  for (int y = 0; y < H; y++) {
    for (int x = 0; x < W; x++) {
      float r = BASE[id][0], g = BASE[id][1], b = BASE[id][2];
      float rb = r, gb = g, bb = b;
      for (int k = 0; k < 4; k++) {
        float dx = x - B[k].x, dy = y - B[k].y, d2 = dx * dx + dy * dy;
        float q = 1.0f / (1.0f + d2 * inv[k]);
        q *= q;
        r += B[k].cr * q; g += B[k].cg * q; b += B[k].cb * q;
        float qb = 1.0f / (1.0f + d2 * invB[k]);
        qb *= qb;
        rb += B[k].cr * qb; gb += B[k].cg * qb; bb += B[k].cb * qb;
      }
      float dth = bay[(y & 3) * 4 + (x & 3)] / 16.0f - 0.47f;
      int i = y * W + x;
      wall[i] = packRGB(r, g, b, dth);
      wallBlur[i] = packRGB(rb * 1.15f + 0.03f, gb * 1.15f + 0.03f, bb * 1.15f + 0.04f, dth);
      dimBg[i] = packRGB(rb * 0.38f, gb * 0.38f, bb * 0.38f, dth);
    }
  }
  // fine stars only on the sharp wallpaper (the glass blurs them away)
  uint32_t s = 12345 + id * 777;
  for (int n = 0; n < 380; n++) {
    s = s * 1664525 + 1013904223;
    int x = (s >> 8) % W;
    s = s * 1664525 + 1013904223;
    int y = (s >> 8) % H;
    s = s * 1664525 + 1013904223;
    int a = 6 + (s >> 24) % 20;
    wall[y * W + x] = Px::mix(0xFFFF, wall[y * W + x], a);
  }
}

void paintWall() { memcpy(fb, wall, NPIX * 2); }
void paintDim() { memcpy(fb, dimBg, NPIX * 2); }
uint32_t keyMix(uint32_t key) { return (key * 2654435761UL) ^ (wallGen * 40503UL) ^ 0x9E3779B9UL; }
uint32_t strHash(const char *s) {
  uint32_t h = 2166136261UL;
  while (*s) h = (h ^ (uint8_t)*s++) * 16777619UL;
  return h;
}
bool useCache(int id, uint32_t key) {
  if (!caches[id] || cacheKey[id] != keyMix(key)) return false;
  memcpy(fb, caches[id], NPIX * 2);
  return true;
}
void storeCache(int id, uint32_t key) {
  if (!caches[id]) caches[id] = (uint16_t *)ps_malloc(NPIX * 2);
  if (!caches[id]) return;
  memcpy(caches[id], fb, NPIX * 2);
  cacheKey[id] = keyMix(key);
}
bool cacheValid(int id, uint32_t key) { return caches[id] && cacheKey[id] == keyMix(key); }
int bufIdx(uint16_t *b) { return b == bufA ? 0 : 1; }
// copy back only a ring (annulus) of a cached background
void restoreAnnulus(const uint16_t *src, float r0, float r1) {
  float r02 = r0 * r0, r12 = r1 * r1;
  int y0 = Px::imax(0, (int)(CY - r1 - 1)), y1 = Px::imin(H - 1, (int)(CY + r1 + 1));
  for (int y = y0; y <= y1; y++) {
    float dy = y + 0.5f - CY, dy2 = dy * dy;
    if (dy2 >= r12) continue;
    int xo = (int)sqrtf(r12 - dy2) + 2;
    int a = Px::imax(0, CX - xo), b = Px::imin(W, CX + xo);
    uint16_t *d = fb + y * W;
    const uint16_t *sr = src + y * W;
    if (dy2 < r02) {
      int xi = (int)sqrtf(r02 - dy2) - 1;
      int ia = CX - xi, ib = CX + xi;
      if (ia > a) memcpy(d + a, sr + a, (ia - a) * 2);
      if (b > ib) memcpy(d + ib, sr + ib, (b - ib) * 2);
    } else {
      memcpy(d + a, sr + a, (b - a) * 2);
    }
  }
}

void iconDisc(float cx, float cy, float r, uint16_t c1, uint16_t c2) {
  int x0 = Px::imax(0, (int)floorf(cx - r - 1)), x1 = Px::imin(W - 1, (int)ceilf(cx + r + 1));
  int y0 = Px::imax(0, (int)floorf(cy - r - 1)), y1 = Px::imin(H - 1, (int)ceilf(cy + r + 1));
  float ro2 = (r + 0.75f) * (r + 0.75f);
  for (int y = y0; y <= y1; y++) {
    float dy = y + 0.5f - cy;
    uint16_t base = Px::mix(c2, c1, (int)(Px::clampf((dy + r) / (2 * r), 0, 1) * 32));
    uint16_t *row = fb + y * W;
    for (int x = x0; x <= x1; x++) {
      float dx = x + 0.5f - cx, d2 = dx * dx + dy * dy;
      if (d2 >= ro2) continue;
      float dist = sqrtf(d2);
      uint16_t c = base;
      float ex = dx / (r * 0.78f), ey = (dy + r * 0.48f) / (r * 0.42f), e = ex * ex + ey * ey;
      if (e < 1) c = Px::mix(0xFFFF, c, (int)((1 - e) * 8));
      float rim = r - dist;
      if (rim < 2.2f) c = Px::mix(0xFFFF, c, (int)((1 - Px::clampf(rim, 0, 2.2f) / 2.2f) * (dy < 0 ? 14 : 6)));
      row[x] = Px::mix(c, row[x], (int)(Px::clampf(r + 0.5f - dist, 0, 1) * 32));
    }
  }
}

void drawWifiIcon(float cx, float cy, uint16_t col) {
  fillCircleAA(cx, cy, 2.2f, col, 32);
  arcAA(cx, cy, 6.5f, 2.2f, 315, 405, col, 32);
  arcAA(cx, cy, 11.5f, 2.2f, 315, 405, col, 32);
  arcAA(cx, cy, 16.5f, 2.2f, 315, 405, col, 32);
}

void drawGlyph(int id, float cx, float cy, float s, uint16_t col) {
  switch (id) {
    case 0:  // gear
      for (int k = 0; k < 8; k++) {
        float a = k * 45 * DEG_TO_RAD;
        lineAA(cx + sinf(a) * 12 * s, cy - cosf(a) * 12 * s, cx + sinf(a) * 19 * s, cy - cosf(a) * 19 * s, 7 * s, col, 32);
      }
      ringAA(cx, cy, 11 * s, 7 * s, col, 32);
      break;
    case 1:  // maze
      arcAA(cx, cy, 19 * s, 3.4f * s, 30, 330, col, 32);
      arcAA(cx, cy, 11.5f * s, 3.4f * s, 210, 480, col, 32);
      lineAA(cx, cy - 11.5f * s, cx, cy - 19 * s, 3.4f * s, col, 32);
      fillCircleAA(cx, cy, 4 * s, RGB565(255, 215, 90), 32);
      break;
    case 2:  // level
      ringAA(cx, cy, 18 * s, 3 * s, col, 32);
      lineAA(cx - 12 * s, cy, cx + 12 * s, cy, 2.5f * s, col, 18);
      lineAA(cx, cy - 12 * s, cx, cy + 12 * s, 2.5f * s, col, 18);
      fillCircleAA(cx + 5 * s, cy - 3 * s, 6.5f * s, col, 32);
      break;
    case 3:  // stopwatch
      ringAA(cx, cy + 3 * s, 15 * s, 3.4f * s, col, 32);
      lineAA(cx, cy - 13 * s, cx, cy - 19 * s, 3.6f * s, col, 32);
      lineAA(cx - 5 * s, cy - 20 * s, cx + 5 * s, cy - 20 * s, 3.6f * s, col, 32);
      lineAA(cx, cy + 3 * s, cx + 6 * s, cy - 5 * s, 3 * s, col, 32);
      break;
    case 4:  // hourglass
      lineAA(cx - 11 * s, cy - 18 * s, cx + 11 * s, cy - 18 * s, 3.4f * s, col, 32);
      lineAA(cx - 11 * s, cy + 18 * s, cx + 11 * s, cy + 18 * s, 3.4f * s, col, 32);
      lineAA(cx - 9 * s, cy - 17 * s, cx + 9 * s, cy + 17 * s, 3 * s, col, 32);
      lineAA(cx + 9 * s, cy - 17 * s, cx - 9 * s, cy + 17 * s, 3 * s, col, 32);
      fillCircleAA(cx, cy + 12 * s, 4.5f * s, col, 32);
      break;
    case 5:  // bulb
      fillCircleAA(cx, cy - 5 * s, 11 * s, col, 32);
      rrectAA(cx, cy + 8 * s, 5 * s, 4 * s, 1.5f * s, col, 32);
      lineAA(cx - 4 * s, cy + 15 * s, cx + 4 * s, cy + 15 * s, 3 * s, col, 32);
      break;
    case 6:  // speech bubble
      rrectAA(cx, cy - 3 * s, 17 * s, 12 * s, 7 * s, col, 32);
      lineAA(cx - 6 * s, cy + 6 * s, cx - 12 * s, cy + 16 * s, 5 * s, col, 32);
      for (int k = -1; k <= 1; k++) fillCircleAA(cx + k * 7 * s, cy - 3 * s, 2.3f * s, APPS[6].c2, 32);
      break;
    case 7:  // info
      fillCircleAA(cx, cy - 13 * s, 3.8f * s, col, 32);
      lineAA(cx, cy - 3 * s, cx, cy + 15 * s, 6 * s, col, 32);
      break;
  }
}

void drawIcon(int id, float cx, float cy, float r) {
  iconDisc(cx, cy, r, APPS[id].c1, APPS[id].c2);
  drawGlyph(id, cx, cy, r / 34.0f, 0xFFFF);
}

void buildIcons() {
  // icon disc + soft drop shadow baked into one sprite: out = mix(sprite, background, alpha)
  static float ai[ICON_D * ICON_D];
  for (int y = 0; y < ICON_D; y++)
    for (int x = 0; x < ICON_D; x++) {
      float a = Px::clampf(ICON_R + 0.5f - hypotf(x + 0.5f - ICON_CX, y + 0.5f - ICON_CY), 0, 1);
      float sd = Px::clampf((ICON_R + 4 - hypotf(x + 0.5f - ICON_CX, y + 0.5f - (ICON_CY + 4))) / 7.0f, 0, 1);
      float as = sd * sd * 0.32f;
      float A = a + as * (1 - a);
      ai[y * ICON_D + x] = A > 0 ? a / A : 0;
      iconA[y * ICON_D + x] = (uint8_t)(A * 32 + 0.5f);
    }
  for (int id = 0; id < NAPPS; id++) {
    for (int y = 0; y < ICON_D; y++) memset(fb + y * W, 0, ICON_D * 2);
    iconDisc(ICON_CX, ICON_CY, ICON_R + 1, APPS[id].c1, APPS[id].c2);
    drawGlyph(id, ICON_CX, ICON_CY, ICON_R / 34.0f, 0xFFFF);
    for (int y = 0; y < ICON_D; y++)
      for (int x = 0; x < ICON_D; x++)
        iconSpr[(id * ICON_D + y) * ICON_D + x] = Px::mix(fb[y * W + x], 0, (int)(ai[y * ICON_D + x] * 32 + 0.5f));
  }
}

void blitIcon(int id, int cx, int cy) {
  int x0 = cx - ICON_CX, y0 = cy - ICON_CY;
  const uint16_t *sp = iconSpr + id * ICON_D * ICON_D;
  for (int sy = 0; sy < ICON_D; sy++) {
    int y = y0 + sy;
    if (y < 0 || y >= H) continue;
    uint16_t *row = fb + y * W;
    for (int sx = 0; sx < ICON_D; sx++) {
      int x = x0 + sx;
      if (x < 0 || x >= W) continue;
      int a = iconA[sy * ICON_D + sx];
      if (a >= 32) row[x] = sp[sy * ICON_D + sx];
      else if (a) row[x] = Px::mix(sp[sy * ICON_D + sx], row[x], a);
    }
  }
}

void drawBattery(int x, int y) {
  uint16_t col = bat.charging ? C_GOOD : (bat.pct >= 0 && bat.pct < 15 ? C_WARN : C_TEXT);
  rrectStrokeAA(x + 14, y, 14, 7.5f, 3, 1.6f, col, 32);
  rrectAA(x + 30, y, 1.5f, 3, 1, col, 32);
  if (bat.pct > 0) {
    float w = 11.0f * bat.pct / 100;
    rrectAA(x + 3 + w, y, w, 4.5f, 1.5f, col, 32);
  }
}

int utf8Len(const String &s) {
  int n = 0;
  for (size_t i = 0; i < s.length(); i++)
    if ((s[i] & 0xC0) != 0x80) n++;
  return n;
}
int wrapText(const String &text, String *lines, int maxLines, int maxChars) {
  int n = 0;
  String cur, word;
  String t = text + " ";
  for (size_t i = 0; i < t.length() && n < maxLines; i++) {
    char c = t[i];
    if (c == ' ' || c == '\n') {
      if (utf8Len(cur) + utf8Len(word) + (cur.length() ? 1 : 0) > maxChars && cur.length()) {
        lines[n++] = cur;
        cur = "";
      }
      if (n >= maxLines) break;
      cur += (cur.length() ? " " : "") + word;
      word = "";
      if (c == '\n' && n < maxLines) {
        lines[n++] = cur;
        cur = "";
      }
    } else {
      word += c;
    }
  }
  if (cur.length() && n < maxLines) lines[n++] = cur;
  return n;
}

// ---------- own CO5300 QSPI driver: big DMA chunks, prepared while the previous one is sent ----------
#define LCD_CHUNK_PX 8192
spi_device_handle_t lcdDev = nullptr;
bool ownDrv = false;
uint16_t *dmaBuf[2] = {nullptr, nullptr};
spi_transaction_ext_t lcdTr[2];

void lcdTx(uint8_t cmd, const uint8_t *d, int n) {
  spi_transaction_t t;
  memset(&t, 0, sizeof(t));
  t.cmd = 0x02;
  t.addr = ((uint32_t)cmd) << 8;
  t.length = n * 8;
  if (n > 0 && n <= 4) {
    t.flags = SPI_TRANS_USE_TXDATA;
    memcpy(t.tx_data, d, n);
  } else if (n > 4) {
    t.tx_buffer = d;
  }
  spi_device_polling_transmit(lcdDev, &t);
}
void lcdWin(int x, int y, int w, int h) {
  int x0 = x + 6, x1 = x + w - 1 + 6, y1 = y + h - 1;
  uint8_t c[4] = {(uint8_t)(x0 >> 8), (uint8_t)x0, (uint8_t)(x1 >> 8), (uint8_t)x1};
  lcdTx(0x2A, c, 4);
  uint8_t r[4] = {(uint8_t)(y >> 8), (uint8_t)y, (uint8_t)(y1 >> 8), (uint8_t)y1};
  lcdTx(0x2B, r, 4);
}
void lcdBlit(int x, int y, const uint16_t *src, int w, int h) {
  lcdWin(x, y, w, h);
  spi_device_acquire_bus(lcdDev, portMAX_DELAY);
  size_t total = (size_t)w * h, done = 0;
  int bi = 0, inflight = 0;
  while (done < total) {
    size_t n = total - done;
    if (n > LCD_CHUNK_PX) n = LCD_CHUNK_PX;
    if (inflight == 2) {
      spi_transaction_t *r;
      spi_device_get_trans_result(lcdDev, &r, portMAX_DELAY);
      inflight--;
    }
    const uint32_t *s32 = (const uint32_t *)(src + done);
    uint32_t *d32 = (uint32_t *)dmaBuf[bi];
    size_t n2 = n / 2;
    for (size_t i = 0; i < n2; i++) {
      uint32_t v = s32[i];
      d32[i] = ((v & 0x00FF00FFUL) << 8) | ((v >> 8) & 0x00FF00FFUL);
    }
    if (n & 1) {
      uint16_t v = src[done + n - 1];
      dmaBuf[bi][n - 1] = (v << 8) | (v >> 8);
    }
    bool last = done + n >= total;
    spi_transaction_ext_t &t = lcdTr[bi];
    memset(&t, 0, sizeof(t));
    t.base.tx_buffer = dmaBuf[bi];
    t.base.length = n * 16;
    t.base.flags = SPI_TRANS_MODE_QIO | (last ? 0 : SPI_TRANS_CS_KEEP_ACTIVE);
    if (done == 0) {
      t.base.cmd = 0x32;
      t.base.addr = 0x002C00;
    } else {
      t.base.flags |= SPI_TRANS_VARIABLE_CMD | SPI_TRANS_VARIABLE_ADDR | SPI_TRANS_VARIABLE_DUMMY;
      t.command_bits = 0;
      t.address_bits = 0;
      t.dummy_bits = 0;
    }
    spi_device_queue_trans(lcdDev, &t.base, portMAX_DELAY);
    inflight++;
    done += n;
    bi ^= 1;
  }
  while (inflight-- > 0) {
    spi_transaction_t *r;
    spi_device_get_trans_result(lcdDev, &r, portMAX_DELAY);
  }
  spi_device_release_bus(lcdDev);
}
// library path: turn the frame into a PSRAM buffer, then send it as usual
uint16_t *rotBuf = nullptr;
void rotateInto(const uint16_t *src, uint16_t *dst, float ang) {
  float c = cosf(ang), sn = sinf(ang);
  int32_t stx = (int32_t)(c * 65536.0f), sty = (int32_t)(-sn * 65536.0f);
  for (int py = 0; py < H; py++) {
    uint16_t *o = dst + py * W;
    float dy = py + 0.5f - CY, hw2 = 233.0f * 233.0f - dy * dy;
    int xa = 0, xb = 0;
    if (hw2 > 0) {
      float hw = sqrtf(hw2);
      xa = Px::imax(0, (int)(CX - hw));
      xb = Px::imin(W, (int)(CX + hw) + 1);
    }
    if (xa > 0) memset(o, 0, xa * 2);
    if (xb < W) memset(o + xb, 0, (W - xb) * 2);
    float dx0 = xa + 0.5f - CX;
    int32_t qx = (int32_t)((CX + c * dx0 + sn * dy) * 65536.0f), qy = (int32_t)((CY - sn * dx0 + c * dy) * 65536.0f);
    for (int px = xa; px < xb; px++) {
      int ix = qx >> 16, iy = qy >> 16;
      o[px] = ((unsigned)ix < (unsigned)W && (unsigned)iy < (unsigned)H) ? src[iy * W + ix] : 0;
      qx += stx;
      qy += sty;
    }
  }
}
// whole frame turned by `ang` around the centre (nearest pixel), only inside the round glass
void lcdBlitRot(const uint16_t *src, float ang) {
  const int ROWS = 16;
  float c = cosf(ang), sn = sinf(ang);
  int32_t stx = (int32_t)(c * 65536.0f), sty = (int32_t)(-sn * 65536.0f);
  lcdWin(0, 0, W, H);
  spi_device_acquire_bus(lcdDev, portMAX_DELAY);
  int bi = 0, inflight = 0;
  for (int y0 = 0; y0 < H; y0 += ROWS) {
    int n = Px::imin(ROWS, H - y0);
    if (inflight == 2) {
      spi_transaction_t *r;
      spi_device_get_trans_result(lcdDev, &r, portMAX_DELAY);
      inflight--;
    }
    uint16_t *out = dmaBuf[bi];
    for (int r = 0; r < n; r++) {
      int py = y0 + r;
      uint16_t *o = out + r * W;
      float dy = py + 0.5f - CY, hw2 = 233.0f * 233.0f - dy * dy;
      int xa = 0, xb = 0;
      if (hw2 > 0) {
        float hw = sqrtf(hw2);
        xa = Px::imax(0, (int)(CX - hw));
        xb = Px::imin(W, (int)(CX + hw) + 1);
      }
      if (xa > 0) memset(o, 0, xa * 2);
      if (xb < W) memset(o + xb, 0, (W - xb) * 2);
      float dx0 = xa + 0.5f - CX;
      int32_t qx = (int32_t)((CX + c * dx0 + sn * dy) * 65536.0f), qy = (int32_t)((CY - sn * dx0 + c * dy) * 65536.0f);
      for (int px = xa; px < xb; px++) {
        int ix = qx >> 16, iy = qy >> 16;
        uint16_t v = ((unsigned)ix < (unsigned)W && (unsigned)iy < (unsigned)H) ? src[iy * W + ix] : 0;
        o[px] = (uint16_t)((v << 8) | (v >> 8));
        qx += stx;
        qy += sty;
      }
    }
    bool last = y0 + n >= H;
    spi_transaction_ext_t &t = lcdTr[bi];
    memset(&t, 0, sizeof(t));
    t.base.tx_buffer = out;
    t.base.length = n * W * 16;
    t.base.flags = SPI_TRANS_MODE_QIO | (last ? 0 : SPI_TRANS_CS_KEEP_ACTIVE);
    if (y0 == 0) {
      t.base.cmd = 0x32;
      t.base.addr = 0x002C00;
    } else {
      t.base.flags |= SPI_TRANS_VARIABLE_CMD | SPI_TRANS_VARIABLE_ADDR | SPI_TRANS_VARIABLE_DUMMY;
    }
    spi_device_queue_trans(lcdDev, &t.base, portMAX_DELAY);
    inflight++;
    bi ^= 1;
  }
  while (inflight-- > 0) {
    spi_transaction_t *r;
    spi_device_get_trans_result(lcdDev, &r, portMAX_DELAY);
  }
  spi_device_release_bus(lcdDev);
}
bool lcdInitOwn(uint32_t hz) {
  dmaBuf[0] = (uint16_t *)heap_caps_malloc(LCD_CHUNK_PX * 2, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
  dmaBuf[1] = (uint16_t *)heap_caps_malloc(LCD_CHUNK_PX * 2, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
  if (!dmaBuf[0] || !dmaBuf[1]) return false;
  spi_device_interface_config_t dc;
  memset(&dc, 0, sizeof(dc));
  dc.command_bits = 8;
  dc.address_bits = 24;
  dc.mode = 0;
  dc.clock_speed_hz = hz;
  dc.spics_io_num = LCD_CS;
  dc.queue_size = 3;
  dc.flags = SPI_DEVICE_HALFDUPLEX;
  return spi_bus_add_device(SPI2_HOST, &dc, &lcdDev) == ESP_OK;
}

void panelLock() { xSemaphoreTake(panelMux, portMAX_DELAY); }
void panelUnlock() { xSemaphoreGive(panelMux); }
void setBright(int b) {
  panelLock();
  if (ownDrv) {
    uint8_t v = (uint8_t)b;
    lcdTx(0x51, &v, 1);
  } else {
    panel->setBrightness(b);
  }
  panelUnlock();
}
void panelPower(bool on) {
  panelLock();
  if (ownDrv) lcdTx(on ? 0x29 : 0x28, nullptr, 0);
  else if (on) panel->displayOn();
  else panel->displayOff();
  panelUnlock();
}
void panelBlit(int x, int y, uint16_t *p, int w, int h) {
  panelLock();
  if (ownDrv) lcdBlit(x, y, p, w, h);
  else panel->draw16bitRGBBitmap(x, y, p, w, h);
  panelUnlock();
}
// second core sends finished frames to the display while the first one draws the next
void flushTask(void *arg) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    uint32_t t = micros();
    blitFrame(flushSrc);
    flushUs = micros() - t;
    flushBusy = false;
  }
}
void waitFlush() {
  while (flushBusy) vTaskDelay(1);
}
// synchronous: show the current buffer now (keeps drawing into the same buffer)
void blitFrame(uint16_t *src) {
  if (ownDrv) {
    float a = dispAng;
    if (fabsf(a) > 0.002f) {
      panelLock();
      lcdBlitRot(src, a);
      panelUnlock();
    } else {
      panelBlit(0, 0, src, W, H);
    }
  } else if (rotBuf && fabsf(dispAng) > 0.002f) {
    rotateInto(src, rotBuf, dispAng);
    panelBlit(0, 0, rotBuf, W, H);
  } else if (flushBE && beBuf) {
    for (int y = 0; y < H; y += 16) {
      int n = Px::imin(16, H - y);
      const uint32_t *s32 = (const uint32_t *)(src + y * W);
      uint32_t *d32 = (uint32_t *)beBuf;
      for (int i = 0; i < n * W / 2; i++) {
        uint32_t v = s32[i];
        d32[i] = ((v & 0x00FF00FFUL) << 8) | ((v >> 8) & 0x00FF00FFUL);
      }
      panelLock();
      panel->draw16bitBeRGBBitmap(0, y, beBuf, W, n);
      panelUnlock();
    }
  } else {
    panelBlit(0, 0, src, W, H);
  }
}
void present() {
  bufTag[bufIdx(fb)] = drawTag;
  drawTag = 0;
  uint32_t t = micros();
  blitFrame(fb);
  flushUs = micros() - t;
  shown = fb;
  frames++;
}
// asynchronous: hand the buffer to the flush task and draw the next frame into the other one
void presentAsync() {
  bufTag[bufIdx(fb)] = drawTag;
  drawTag = 0;
  waitFlush();
  flushSrc = fb;
  shown = fb;
  flushBusy = true;
  xTaskNotifyGive(flushTaskH);
  fb = bg = (fb == bufA) ? bufB : bufA;
  gfx->setFB(fb);
  frames++;
}

void showScreen(const String &title, const String &body, uint16_t col) {
  gfx->fillScreen(0);
  textC(title.c_str(), CY - 30, F_TITLE, col);
  String lines[6];
  int n = wrapText(body, lines, 6, 22);
  for (int i = 0; i < n; i++) textC(lines[i].c_str(), CY + 12 + i * 24, F_BODY, C_TEXT);
  present();
}

// ======================================================================
// Settings, Wi-Fi, power
// ======================================================================
void loadCfg() {
  cfg.bright = prefs.getUChar("bright", 180);
  if (cfg.bright < 10) cfg.bright = 10;
  cfg.timeout = prefs.getUShort("tmo", 15);
  cfg.aod = prefs.getBool("aod", false);
  cfg.face = prefs.getUChar("face", 0);
  cfg.wifi = prefs.getBool("wifi", true);
  cfg.saver = prefs.getBool("saver", false);
  cfg.anim = prefs.getBool("anim", true);
  cfg.wallId = prefs.getUChar("wall", 0) % 4;
  cfg.tswap = prefs.getBool("tswap", false);
  cfg.autorot = prefs.getBool("autorot", true);
  cfg.tfx = prefs.getBool("tfx", false);
  cfg.tfy = prefs.getBool("tfy", false);
}
void saveCfg() {
  prefs.putUChar("bright", cfg.bright);
  prefs.putUShort("tmo", cfg.timeout);
  prefs.putBool("aod", cfg.aod);
  prefs.putUChar("face", cfg.face);
  prefs.putBool("wifi", cfg.wifi);
  prefs.putBool("saver", cfg.saver);
  prefs.putBool("anim", cfg.anim);
  prefs.putUChar("wall", cfg.wallId);
  prefs.putBool("tswap", cfg.tswap);
  prefs.putBool("autorot", cfg.autorot);
  prefs.putBool("tfx", cfg.tfx);
  prefs.putBool("tfy", cfg.tfy);
}

bool wifiSaved() {
  wifi_config_t conf;
  if (esp_wifi_get_config(WIFI_IF_STA, &conf) != ESP_OK) return false;
  return conf.sta.ssid[0] != 0;
}
void wifiOn() {
  if (wifiBroken || WiFi.getMode() != WIFI_OFF) return;
  Serial.printf("[wifi] heap %u, internal free %u, largest block %u\n", (unsigned)ESP.getFreeHeap(),
                (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
  if (!WiFi.mode(WIFI_STA)) {
    // keep working as an offline watch instead of crashing in the network stack
    Serial.println("[wifi] WiFi.mode(STA) FAILED, running offline");
    wifiBroken = true;
    return;
  }
  Serial.println("[wifi] mode STA ok");
  WiFi.setAutoReconnect(true);
  WiFi.setSleep(true);
  if (!sntpStarted) {
    sntp_set_time_sync_notification_cb(onTimeSync);
    configTzTime(TZ_STR, "pool.ntp.org", "time.google.com");
    sntpStarted = true;
  }
  if (wifiSaved()) WiFi.begin();
}
void wifiOff() {
  if (portalActive) return;
  if (WiFi.getMode() != WIFI_OFF) {
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
  }
}
void applyWifi() {
  if (cfg.wifi && !(cfg.saver && !screenOn)) wifiOn();
  else wifiOff();
}
void startPortal() {
  if (portalActive || wifiBroken) return;
  if (WiFi.getMode() == WIFI_OFF) wifiOn();
  web.stop();
  wm.setConfigPortalBlocking(false);
  wm.setConfigPortalTimeout(600);
  wm.startConfigPortal(apName.c_str());
  portalActive = true;
  portalStart = millis();
}
void stopPortal() {
  if (!portalActive) return;
  wm.stopConfigPortal();
  portalActive = false;
  web.begin();
}

void aodDraw() {
  gfx->fillScreen(0);
  struct tm t;
  bool ok = getNow(t);
  int off = ok ? ((t.tm_min % 5) - 2) * 5 : 0;
  char buf[24];
  if (ok) strftime(buf, sizeof(buf), "%H:%M", &t);
  else strcpy(buf, "--:--");
  textAt(buf, CX + off, CY + 31 + off, F_AOD, RGB565(170, 172, 185), 1);
  if (ok) {
    snprintf(buf, sizeof(buf), "%s, %d %s", DAYS[t.tm_wday], t.tm_mday, MONTHS[t.tm_mon]);
    textAt(buf, CX + off, CY - 52 + off, F_BODY, RGB565(110, 112, 125), 1);
  }
  if (bat.pct >= 0) {
    snprintf(buf, sizeof(buf), "%d%%", bat.pct);
    textAt(buf, CX + off, CY + 80 + off, F_SMALL, bat.charging ? C_GOOD : RGB565(110, 112, 125), 1);
  }
  present();
}

Screen *top() { return stackS[depth - 1]; }

void sleepScreen() {
  if (!screenOn) return;
  while (depth > 1) {
    top()->leave();
    depth--;
  }
  tr.active = false;
  gs.down = false;
  screenOn = false;
  pmuRead();
  if (cfg.aod) {
    aodDraw();
    curBright = 30;
    setBright(curBright);
  } else {
    gfx->fillScreen(0);
    present();
    curBright = 0;
    setBright(0);
    panelPower(false);
  }
  setCpuFrequencyMhz(80);
  applyWifi();
  if (WiFi.getMode() != WIFI_OFF) esp_wifi_set_ps(WIFI_PS_MAX_MODEM);
}
void wakeScreen() {
  lastInput = millis();
  if (screenOn) return;
  setCpuFrequencyMhz(240);
  if (!cfg.aod) panelPower(true);
  curBright = 0;
  setBright(0);
  screenOn = true;
  dirty = true;
  pmuRead();
  applyWifi();
  if (WiFi.getMode() != WIFI_OFF) esp_wifi_set_ps(WIFI_PS_MIN_MODEM);
  stackS[0]->resume();
}

void powerTick(uint32_t now) {
  static uint32_t lastRamp = 0;
  if (!screenOn) return;
  Screen *s = top();
  int tgt = s->brightOverride() >= 0 ? s->brightOverride() : cfg.bright;
  bool lock = s->keepAwake() || tmr.done || gs.down || portalActive;
  // signed: lastInput can be a few ms newer than the loop's "now"
  int32_t idle = (int32_t)(millis() - lastInput), to = (int32_t)cfg.timeout * 1000;
  if (idle < 0) idle = 0;
  if (!lock && idle > to) {
    sleepScreen();
    return;
  }
  if (!lock && idle + 4000 > to) tgt = Px::imax(4, tgt / 5);
  if (curBright != tgt && now - lastRamp >= 12) {
    lastRamp = now;
    int d = tgt - curBright, st = Px::imax(2, abs(d) / 5);
    curBright += d > 0 ? Px::imin(st, d) : Px::imax(-st, d);
    setBright(curBright);
  }
}

// ======================================================================
// Navigation and transitions
// ======================================================================
uint8_t inverseTrans(uint8_t t) {
  switch (t) {
    case TR_SLIDE_L: return TR_SLIDE_R;
    case TR_SLIDE_R: return TR_SLIDE_L;
    case TR_SLIDE_D: return TR_SLIDE_U;
    case TR_SLIDE_U: return TR_SLIDE_D;
    case TR_ZOOM_IN: return TR_ZOOM_OUT;
    case TR_ZOOM_OUT: return TR_ZOOM_IN;
    default: return t;
  }
}
void startTrans(uint8_t type, int px, int py) {
  top()->draw();
  drawTag = 0;
  memcpy(nbuf, fb, NPIX * 2);
  tr.type = type;
  tr.px = px;
  tr.py = py;
  tr.dur = (type == TR_ZOOM_IN || type == TR_ZOOM_OUT) ? 300 : 260;
  tr.t0 = millis();
  tr.active = true;
}
void navPush(Screen *s, uint8_t type, int px, int py) {
  if (depth >= 8) return;
  bool anim = cfg.anim && screenOn && type != TR_NONE && s->animated() && top()->animated();
  if (anim) memcpy(snap, shown, NPIX * 2);
  tr.active = false;
  stackS[depth] = s;
  stackT[depth] = type;
  stackPX[depth] = px;
  stackPY[depth] = py;
  depth++;
  s->enter();
  dirty = true;
  if (anim) startTrans(type, px, py);
}
void navPop() {
  if (depth <= 1) return;
  Screen *old = top();
  uint8_t type = inverseTrans(stackT[depth - 1]);
  int px = stackPX[depth - 1], py = stackPY[depth - 1];
  bool anim = cfg.anim && screenOn && type != TR_NONE && old->animated() && stackS[depth - 2]->animated();
  if (anim) memcpy(snap, shown, NPIX * 2);
  tr.active = false;
  old->leave();
  depth--;
  top()->resume();
  dirty = true;
  if (anim) startTrans(type, px, py);
}
void navHome() {
  if (depth <= 1) return;
  bool anim = cfg.anim && screenOn && top()->animated();
  if (anim) memcpy(snap, shown, NPIX * 2);
  tr.active = false;
  while (depth > 1) {
    top()->leave();
    depth--;
  }
  top()->resume();
  dirty = true;
  if (anim) startTrans(TR_ZOOM_OUT, CX, CY);
}
void refreshFade() {
  if (!cfg.anim) { dirty = true; return; }
  memcpy(snap, shown, NPIX * 2);
  startTrans(TR_FADE, CX, CY);
}
bool trySwipeBack(int dx, int dy) {
  if (depth <= 1) return false;
  if (abs(dx) < 70 || abs(dx) < abs(dy) * 1.4f) return false;
  bool leftward = stackT[depth - 1] == TR_SLIDE_R;
  if ((leftward && dx < 0) || (!leftward && dx > 0)) {
    navPop();
    return true;
  }
  return false;
}
void Screen::onUp(int x, int y, int dx, int dy, float vx, float vy, bool tap) {
  if (!tap) trySwipeBack(dx, dy);
}

void compose(float e) {
  int s;
  switch (tr.type) {
    case TR_SLIDE_L:
      s = (int)(e * W);
      for (int y = 0; y < H; y++) {
        uint16_t *o = fb + y * W;
        memcpy(o, snap + y * W + s, (W - s) * 2);
        memcpy(o + (W - s), nbuf + y * W, s * 2);
      }
      break;
    case TR_SLIDE_R:
      s = (int)(e * W);
      for (int y = 0; y < H; y++) {
        uint16_t *o = fb + y * W;
        memcpy(o, nbuf + y * W + (W - s), s * 2);
        memcpy(o + s, snap + y * W, (W - s) * 2);
      }
      break;
    case TR_SLIDE_D:
      s = (int)(e * H);
      for (int y = 0; y < H; y++) memcpy(fb + y * W, y < s ? nbuf + (H - s + y) * W : snap + (y - s) * W, W * 2);
      break;
    case TR_SLIDE_U:
      s = (int)(e * H);
      for (int y = 0; y < H; y++) memcpy(fb + y * W, y < H - s ? snap + (y + s) * W : nbuf + (y - (H - s)) * W, W * 2);
      break;
    case TR_ZOOM_IN:
    case TR_ZOOM_OUT: {
      float far = 0;
      int cxs[4] = {0, W, 0, W}, cys[4] = {0, 0, H, H};
      for (int k = 0; k < 4; k++) far = fmaxf(far, hypotf(cxs[k] - tr.px, cys[k] - tr.py));
      bool in = tr.type == TR_ZOOM_IN;
      float r = in ? e * far : (1 - e) * far;
      uint16_t *base = in ? snap : nbuf, *top = in ? nbuf : snap;
      for (int y = 0; y < H; y++) {
        memcpy(fb + y * W, base + y * W, W * 2);
        float dy = y + 0.5f - tr.py;
        if (fabsf(dy) >= r) continue;
        float hw = sqrtf(r * r - dy * dy);
        int x0 = Px::imax(0, (int)(tr.px - hw)), x1 = Px::imin(W, (int)(tr.px + hw));
        if (x1 > x0) memcpy(fb + y * W + x0, top + y * W + x0, (x1 - x0) * 2);
      }
      break;
    }
    default: {
      int a = (int)(e * 32);
      for (int i = 0; i < NPIX; i++) fb[i] = Px::mix(nbuf[i], snap[i], a);
    }
  }
}
void transStep(uint32_t now) {
  float e = (int32_t)(millis() - tr.t0) / (float)tr.dur;
  if (e < 0) e = 0;
  if (e >= 1) e = 1;
  compose(Px::ease(e));
  presentAsync();
  if (e >= 1) {
    tr.active = false;
    dirty = true;
  }
}

// ======================================================================
// Input: gestures and buttons
// ======================================================================
void onPwr() {
  if (!screenOn) { wakeScreen(); return; }
  lastInput = millis();
  if (tmr.done) { tmr.done = false; dirty = true; return; }
  if (depth > 1) navHome();
  else sleepScreen();
}
void onBack() {
  if (!screenOn) { wakeScreen(); return; }
  lastInput = millis();
  if (depth > 1) navPop();
}

void gestureFeed(bool p, int x, int y, uint32_t now) {
  if (p) lastInput = now;
  if (p && !gs.down) {
    gs.down = true;
    gs.moved = gs.longDone = false;
    gs.x0 = gs.x = gs.lx = x;
    gs.y0 = gs.y = gs.ly = y;
    gs.t0 = gs.lt = now;
    gs.vx = gs.vy = 0;
    gs.ignore = (!screenOn && !sim.active) || tr.active;
    if (!screenOn) {
      wakeScreen();
      if (gs.ignore) return;
    }
    if (gs.ignore) return;
    gs.edge = depth > 1 && x < 40 && top()->backByEdge();
    if (!gs.edge) top()->onDown(x, y);
    return;
  }
  if (p && gs.down) {
    if (gs.ignore) return;
    float dt = (int32_t)(now - gs.lt) / 1000.0f;
    if (dt > 0.001f) {
      gs.vx = gs.vx * 0.5f + (x - gs.lx) / dt * 0.5f;
      gs.vy = gs.vy * 0.5f + (y - gs.ly) / dt * 0.5f;
    }
    gs.lx = gs.x = x;
    gs.ly = gs.y = y;
    gs.lt = now;
    if (!gs.moved && (abs(x - gs.x0) > 12 || abs(y - gs.y0) > 12)) gs.moved = true;
    if (!gs.moved && !gs.longDone && (int32_t)(now - gs.t0) > 600) {
      gs.longDone = true;
      if (!gs.edge) top()->onLong(x, y);
    }
    if (gs.moved && !gs.edge) top()->onDrag(x, y, x - gs.x0, y - gs.y0);
    return;
  }
  if (!p && gs.down) {
    gs.down = false;
    if (gs.ignore) return;
    int dx = gs.x - gs.x0, dy = gs.y - gs.y0;
    if ((int32_t)(now - gs.lt) > 90) gs.vx = gs.vy = 0;
    bool tap = !gs.moved && !gs.longDone;
    if (gs.edge) {
      if (dx > 60 && abs(dx) > abs(dy)) navPop();
      else if (tap) {
        top()->onDown(gs.x0, gs.y0);
        top()->onUp(gs.x, gs.y, 0, 0, 0, 0, true);
      }
      return;
    }
    top()->onUp(gs.x, gs.y, dx, dy, gs.vx, gs.vy, tap);
  }
}

void inputTick(uint32_t now) {
  static uint32_t lastPoll = 0, lastBtn = 0;
  static bool pwrWas = false, bootWas = false;
  if (sim.active) {
    if (now - lastPoll >= 8) {
      lastPoll = now;
      int x = 0, y = 0;
      bool p = touchSample(x, y);
      gestureFeed(p, x, y, now);
    }
  } else {
    TSample ts;
    bool any = false;
    while (touchPop(ts)) {
      any = true;
      gestureFeed(ts.p, ts.x, ts.y, ts.t);
    }
    if (!any && gs.down && !gs.ignore && !gs.moved && !gs.longDone && (int32_t)(millis() - gs.t0) > 600) {
      gs.longDone = true;  // finger resting: long press
      if (!gs.edge) top()->onLong(gs.x, gs.y);
    }
  }
  if (now - lastBtn >= 40) {
    lastBtn = now;
    bool p = pwrPressed();
    if (p && !pwrWas) onPwr();
    pwrWas = p;
    bool b = digitalRead(BOOT_BTN) == LOW;
    if (b && !bootWas && !(screenOn && top()->handlesBoot())) onBack();
    bootWas = b;
  }
}

// ======================================================================
// Messages
// ======================================================================
void addMessage(const String &text, const String &from);

// ======================================================================
// Tilt maze (QMI8658 accelerometer)
// ======================================================================
#define RINGS 7
const int ringCount[RINGS] = {1, 6, 12, 12, 24, 24, 24};
float ringR[RINGS + 1];
uint8_t openIn[RINGS][24], openCW[RINGS][24], visited[RINGS][24];
bool mazeAbort = false;

void loadTilt();
bool imuAccel(float &ax, float &ay);
void bgService() {
  web.handleClient();
  if (otaStarted) ArduinoOTA.handle();
}

int parentOf(int r, int j) {
  if (r == 1) return 0;
  return (ringCount[r] == 2 * ringCount[r - 1]) ? j / 2 : j;
}
int neighbours(int r, int j, Cell *out) {
  int n = 0;
  if (r == 0) {
    for (int k = 0; k < ringCount[1]; k++) out[n++] = {1, (int8_t)k};
    return n;
  }
  int c = ringCount[r];
  out[n++] = {(int8_t)r, (int8_t)((j + 1) % c)};
  out[n++] = {(int8_t)r, (int8_t)((j - 1 + c) % c)};
  out[n++] = {(int8_t)(r - 1), (int8_t)parentOf(r, j)};
  if (r + 1 < RINGS) {
    if (ringCount[r + 1] == 2 * c) {
      out[n++] = {(int8_t)(r + 1), (int8_t)(2 * j)};
      out[n++] = {(int8_t)(r + 1), (int8_t)(2 * j + 1)};
    } else {
      out[n++] = {(int8_t)(r + 1), (int8_t)j};
    }
  }
  return n;
}
void carve(Cell a, Cell b) {
  if (a.r == b.r) {
    int c = ringCount[a.r];
    if (b.j == (a.j + 1) % c) openCW[a.r][a.j] = 1;
    else openCW[b.r][b.j] = 1;
  } else {
    Cell outer = (a.r > b.r) ? a : b;
    openIn[outer.r][outer.j] = 1;
  }
}
void generateMaze() {
  memset(openIn, 0, sizeof(openIn));
  memset(openCW, 0, sizeof(openCW));
  memset(visited, 0, sizeof(visited));
  static Cell stack[200];
  int sp = 0;
  stack[sp++] = {0, 0};
  visited[0][0] = 1;
  while (sp > 0) {
    Cell cur = stack[sp - 1];
    Cell nb[6], cand[6];
    int n = neighbours(cur.r, cur.j, nb), m = 0;
    for (int i = 0; i < n; i++)
      if (!visited[nb[i].r][nb[i].j]) cand[m++] = nb[i];
    if (m == 0) { sp--; continue; }
    Cell nx = cand[esp_random() % m];
    carve(cur, nx);
    visited[nx.r][nx.j] = 1;
    stack[sp++] = nx;
  }
}
void thickLine(float x0, float y0, float x1, float y1, int rad, uint16_t col) {
  int steps = Px::imax(1, (int)hypotf(x1 - x0, y1 - y0));
  for (int i = 0; i <= steps; i++) {
    float t = (float)i / steps;
    gfx->fillCircle(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t, rad, col);
  }
}
void thickArc(float r, float a0, float a1, int rad, uint16_t col) {
  int steps = Px::imax(2, (int)(r * (a1 - a0)));
  for (int i = 0; i <= steps; i++) {
    float a = a0 + (a1 - a0) * i / steps;
    gfx->fillCircle(CX + cosf(a) * r, CY + sinf(a) * r, rad, col);
  }
}
void drawMaze() {
  gfx->fillScreen(0);
  gfx->fillCircle(CX, CY, ringR[RINGS], C_FLOOR);
  for (int i = 0; i < 6; i++) gfx->fillCircle(CX, CY, ringR[1] - 6 - i * 4, i % 2 ? C_GOAL2 : C_GOAL);
  for (int r = 1; r < RINGS; r++) {
    int c = ringCount[r];
    for (int j = 0; j < c; j++) {
      float a0 = j * 2 * PI / c, a1 = (j + 1) * 2 * PI / c;
      if (!openIn[r][j]) thickArc(ringR[r], a0, a1, 2, C_WALL);
      if (!openCW[r][j])
        thickLine(CX + cosf(a1) * ringR[r], CY + sinf(a1) * ringR[r], CX + cosf(a1) * ringR[r + 1], CY + sinf(a1) * ringR[r + 1], 2, C_WALL);
    }
  }
  thickArc(ringR[RINGS], 0, 2 * PI, 3, C_WALL);
  for (int i = 0; i < NPIX; i++) wallMask[i] = (bg[i] == C_WALL);
}

#define BALL_R 8
#define BALL_D (2 * BALL_R + 1)
uint16_t ballSprite[BALL_D * BALL_D];
uint8_t ballAlpha[BALL_D * BALL_D];
float bx, by, vx, vy;
int drawnX = -1, drawnY = -1;
float cosT[16], sinT[16];
uint32_t mazeStartMs, mazeLastUs;

void makeBallSprite() {
  for (int y = 0; y < BALL_D; y++)
    for (int x = 0; x < BALL_D; x++) {
      float dx = x - BALL_R, dy = y - BALL_R;
      int i = y * BALL_D + x;
      ballAlpha[i] = sqrtf(dx * dx + dy * dy) <= BALL_R + 0.3f;
      float k = Px::clampf(1.15f - hypotf(dx + 3, dy + 3) / (BALL_R * 1.6f), 0.25f, 1.0f);
      ballSprite[i] = RGB565(255 * k, 200 * k, 60 * k);
    }
  for (int k = 0; k < 16; k++) {
    cosT[k] = cosf(k * PI / 8);
    sinT[k] = sinf(k * PI / 8);
  }
}
bool hitsWall(float x, float y) {
  for (int k = 0; k < 16; k++) {
    int px = (int)(x + cosT[k] * BALL_R), py = (int)(y + sinT[k] * BALL_R);
    if (px < 0 || py < 0 || px >= W || py >= H) return true;
    if (wallMask[py * W + px]) return true;
  }
  return false;
}
// direction pointing away from the wall the ball touches at (x, y)
bool contactNormal(float x, float y, float &nx, float &ny) {
  float sx = 0, sy = 0;
  for (int k = 0; k < 16; k++) {
    int px = (int)(x + cosT[k] * (BALL_R + 0.5f)), py = (int)(y + sinT[k] * (BALL_R + 0.5f));
    if (px < 0 || py < 0 || px >= W || py >= H || wallMask[py * W + px]) { sx -= cosT[k]; sy -= sinT[k]; }
  }
  float m = hypotf(sx, sy);
  if (m < 0.01f) return false;
  nx = sx / m;
  ny = sy / m;
  return true;
}
void drawBall() {
  static uint16_t tmp[80 * 80];
  int nx = (int)lroundf(bx), ny = (int)lroundf(by);
  if (nx == drawnX && ny == drawnY) return;
  int x0 = nx - BALL_R, y0 = ny - BALL_R, x1 = nx + BALL_R, y1 = ny + BALL_R;
  if (drawnX >= 0) {
    x0 = Px::imin(x0, drawnX - BALL_R);
    y0 = Px::imin(y0, drawnY - BALL_R);
    x1 = Px::imax(x1, drawnX + BALL_R);
    y1 = Px::imax(y1, drawnY + BALL_R);
  }
  x0 = Px::imax(0, x0) & ~1;
  y0 = Px::imax(0, y0) & ~1;
  x1 = Px::imin(W - 1, x1 | 1);
  y1 = Px::imin(H - 1, y1 | 1);
  int w = x1 - x0 + 1, h = y1 - y0 + 1;
  if (w > 80 || h > 80) {
    panelBlit(0, 0, bg, W, H);
    x0 = Px::imax(0, nx - BALL_R) & ~1;
    y0 = Px::imax(0, ny - BALL_R) & ~1;
    x1 = Px::imin(W - 1, (nx + BALL_R) | 1);
    y1 = Px::imin(H - 1, (ny + BALL_R) | 1);
    w = x1 - x0 + 1;
    h = y1 - y0 + 1;
  }
  for (int y = 0; y < h; y++) memcpy(&tmp[y * w], &bg[(y0 + y) * W + x0], w * 2);
  for (int sy = 0; sy < BALL_D; sy++)
    for (int sx = 0; sx < BALL_D; sx++) {
      int px = nx - BALL_R + sx - x0, py = ny - BALL_R + sy - y0;
      if (px < 0 || py < 0 || px >= w || py >= h) continue;
      int si = sy * BALL_D + sx;
      if (ballAlpha[si]) tmp[py * w + px] = ballSprite[si];
    }
  panelBlit(x0, y0, tmp, w, h);
  drawnX = nx;
  drawnY = ny;
}

bool imuOk = false;
void imuInit() {
  uint8_t who = 0;
  i2cRead(IMU_ADDR, 0x00, &who, 1);
  imuOk = (who == 0x05);
  i2cWrite(IMU_ADDR, 0x60, 0xB0);
  delay(30);
  i2cWrite(IMU_ADDR, 0x02, 0x40);
  i2cWrite(IMU_ADDR, 0x03, 0x15);
  i2cWrite(IMU_ADDR, 0x04, 0x55);
  i2cWrite(IMU_ADDR, 0x08, 0x03);
  delay(50);
}
bool imuAccel(float &ax, float &ay) {
  uint8_t b[4];
  if (!i2cRead(IMU_ADDR, 0x35, b, 4)) return false;
  ax = (int16_t)(b[0] | (b[1] << 8)) / 8192.0f;
  ay = (int16_t)(b[2] | (b[3] << 8)) / 8192.0f;
  return true;
}
bool readAvg(float &x, float &y, int n) {
  float sx = 0, sy = 0, ax, ay;
  int k = 0;
  for (int i = 0; i < n; i++) {
    if (imuAccel(ax, ay)) { sx += ax; sy += ay; k++; }
    delay(8);
  }
  if (!k) return false;
  x = sx / k;
  y = sy / k;
  return true;
}

float baseX = 0, baseY = 0, uRx = 1, uRy = 0, uDx = 0, uDy = 1;
void loadTilt() {
  if (prefs.getBool("tiltok", false)) {
    uRx = prefs.getFloat("rx", 1); uRy = prefs.getFloat("ry", 0);
    uDx = prefs.getFloat("dx", 0); uDy = prefs.getFloat("dy", 1);
  }
}

void arrowScreen(float dx, float dy) {
  gfx->fillScreen(0);
  float px = -dy, py = dx;
  int tipX = CX + dx * 150, tipY = CY + dy * 150, bX = CX + dx * 60, bY = CY + dy * 60;
  gfx->fillTriangle(tipX, tipY, bX + px * 50, bY + py * 50, bX - px * 50, bY - py * 50, C_WALL);
  thickLine(CX - dx * 60, CY - dy * 60, bX, bY, 12, C_WALL);
  int ty = (dy > 0.5f) ? CY - 130 : CY + 120;
  textC("Нахили сюди", ty, F_TITLE, C_TEXT);
  textC("опусти край зі стрілкою", ty + 30, F_BODY, C_GOAL);
  present();
}
bool abortCheck() {
  bgService();
  if (pwrPressed()) {
    while (pwrPressed()) delay(20);
    mazeAbort = true;
  }
  return mazeAbort;
}
void waitTilt(float &ox, float &oy) {
  int held = 0;
  float sx = 0, sy = 0;
  while (held < 25) {
    float x, y;
    readAvg(x, y, 2);
    float dx = x - baseX, dy = y - baseY;
    if (hypotf(dx, dy) > 0.30f) { held++; sx += dx; sy += dy; }
    else { held = 0; sx = sy = 0; }
    if (abortCheck()) return;
  }
  float m = hypotf(sx, sy);
  ox = sx / m;
  oy = sy / m;
}
void waitFlat() {
  int held = 0;
  while (held < 20) {
    float x, y;
    readAvg(x, y, 2);
    if (hypotf(x - baseX, y - baseY) < 0.12f) held++;
    else held = 0;
    if (abortCheck()) return;
  }
}
void tiltCalibrate() {
  showScreen("Калібрування", "тримай рівно...", C_WALL);
  delay(1200);
  readAvg(baseX, baseY, 40);
  arrowScreen(1, 0);
  waitTilt(uRx, uRy);
  if (mazeAbort) return;
  showScreen("OK!", "поверни рівно", C_GOAL);
  waitFlat();
  if (mazeAbort) return;
  arrowScreen(0, 1);
  float dx = 0, dy = 1;
  waitTilt(dx, dy);
  if (mazeAbort) return;
  float dot = dx * uRx + dy * uRy;
  dx -= dot * uRx;
  dy -= dot * uRy;
  float m = hypotf(dx, dy);
  if (m > 0.2f) { uDx = dx / m; uDy = dy / m; }
  else { uDx = -uRy; uDy = uRx; }
  prefs.putBool("tiltok", true);
  prefs.putFloat("rx", uRx); prefs.putFloat("ry", uRy);
  prefs.putFloat("dx", uDx); prefs.putFloat("dy", uDy);
  showScreen("Готово!", "поверни рівно", C_GOAL);
  waitFlat();
}
void mazeNewGame() {
  generateMaze();
  drawMaze();
  int r = RINGS - 1, c = ringCount[r], j = esp_random() % c;
  float a = (j + 0.5f) * 2 * PI / c, rr = (ringR[r] + ringR[r + 1]) / 2;
  bx = CX + cosf(a) * rr;
  by = CY + sinf(a) * rr;
  vx = vy = 0;
  drawnX = drawnY = -1;
  panelBlit(0, 0, bg, W, H);
  drawBall();
  mazeStartMs = millis();
  mazeLastUs = micros();
}
void mazeEnter() {
  mazeAbort = false;
  if (!imuOk) {
    showScreen("Помилка", "датчик нахилу не знайдено", C_WARN);
    delay(1500);
    mazeAbort = true;
    return;
  }
  if (prefs.getBool("tiltok", false)) {
    loadTilt();
    showScreen("Лабіринт", "тримай рівно...", C_WALL);
    delay(800);
    readAvg(baseX, baseY, 40);
  } else {
    tiltCalibrate();
    if (mazeAbort) return;
    readAvg(baseX, baseY, 40);
  }
  mazeNewGame();
}
void mazeLoop() {
  if (!imuOk) return;
  if (digitalRead(BOOT_BTN) == LOW) {
    tiltCalibrate();
    if (mazeAbort) return;
    readAvg(baseX, baseY, 40);
    mazeNewGame();
    return;
  }
  uint32_t now = micros();
  float dt = fminf(0.04f, (now - mazeLastUs) / 1e6f);
  mazeLastUs = now;
  float ax, ay;
  if (!imuAccel(ax, ay)) return;
  float dX = ax - baseX, dY = ay - baseY;
  float tx = dX * uRx + dY * uRy, ty = dX * uDx + dY * uDy;
  vx += tx * 1100.0f * dt;
  vy += ty * 1100.0f * dt;
  float damp = powf(0.25f, dt);
  vx *= damp;
  vy *= damp;
  float sp = hypotf(vx, vy);
  if (sp > 450) { vx *= 450 / sp; vy *= 450 / sp; }
  float mx = vx * dt, my = vy * dt;
  int steps = Px::imax(1, (int)ceilf(fmaxf(fabsf(mx), fabsf(my))));
  float sx = mx / steps, sy = my / steps;
  for (int i = 0; i < steps; i++) {
    if (!hitsWall(bx + sx, by + sy)) { bx += sx; by += sy; continue; }
    float nx, ny;
    if (contactNormal(bx + sx, by + sy, nx, ny)) {
      // drop only the part of the motion that goes into the wall: the ball slides along it
      float vn = vx * nx + vy * ny;
      if (vn < 0) { vx -= 1.25f * vn * nx; vy -= 1.25f * vn * ny; }
      float sn = sx * nx + sy * ny;
      if (sn < 0) { sx -= sn * nx; sy -= sn * ny; }
      if (!hitsWall(bx + sx, by + sy)) { bx += sx; by += sy; continue; }
    }
    // tight corner: move along whichever axis is free
    if (!hitsWall(bx + sx, by)) bx += sx;
    else { sx = 0; vx *= -0.2f; }
    if (!hitsWall(bx, by + sy)) by += sy;
    else { sy = 0; vy *= -0.2f; }
  }
  drawBall();
  if (hypotf(bx - CX, by - CY) < ringR[1] - BALL_R - 4) {
    char buf[32];
    snprintf(buf, sizeof(buf), "час %.1f с", (millis() - mazeStartMs) / 1000.0f);
    showScreen("Пройдено!", buf, C_GOAL);
    uint32_t t0 = millis();
    while (millis() - t0 < 2500) { bgService(); delay(10); }
    mazeNewGame();
  }
}

// ======================================================================
// Screens
// ======================================================================
void faceDigital() {
  struct tm t;
  bool ok = getNow(t);
  char buf[40], pb[12];
  if (ok) snprintf(buf, sizeof(buf), "%s, %d %s", DAYS[t.tm_wday], t.tm_mday, MONTHS[t.tm_mon]);
  else strcpy(buf, "час не задано");
  if (bat.pct >= 0) snprintf(pb, sizeof(pb), "%d%%", bat.pct);
  else strcpy(pb, "USB");
  bool wf = WiFi.status() == WL_CONNECTED;
  uint32_t key = strHash(buf) ^ (strHash(pb) * 31) ^ (wf ? 0x55 : 0) ^ (bat.charging ? 0xAA00 : 0) ^ 0xD1;
  if (!useCache(CA_FACE, key)) {
    paintWall();
    ringAA(CX, CY, 221, 2, 0xFFFF, 5);
    int tw = textW(buf, F_BODY);
    glass(CX, CY - 112, tw / 2 + 24, 23, 23, 0, 0);
    textC(buf, CY - 105, F_BODY, C_TEXT);
    int pw = textW(pb, F_BODY);
    int total = 32 + 6 + pw + (wf ? 34 : 0);
    glass(CX, CY + 112, total / 2 + 22, 23, 23, 0, 0);
    int x = CX - total / 2;
    drawBattery(x, CY + 112);
    textAt(pb, x + 38, CY + 119, F_BODY, C_TEXT, 0);
    if (wf) drawWifiIcon(x + total - 12, CY + 120, C_TEXT);
    storeCache(CA_FACE, key);
  }
  if (ok) arcAA(CX, CY, 221, 5, 0, (t.tm_sec + 1) * 6.0f, C_ACCENT, 32);
  if (ok) strftime(buf, sizeof(buf), "%H:%M", &t);
  else strcpy(buf, "--:--");
  textC(buf, CY + 46, F_TIME, ok ? C_TEXT : C_DIM);
}

void hand(float deg, float len, float tail, float w, uint16_t col) {
  float a = deg * DEG_TO_RAD, sa = sinf(a), ca = cosf(a);
  lineAA(CX - sa * tail + 3, CY + ca * tail + 4, CX + sa * len + 3, CY - ca * len + 4, w + 2, 0, 12);
  lineAA(CX - sa * tail, CY + ca * tail, CX + sa * len, CY - ca * len, w, col, 32);
}
void faceAnalog() {
  struct tm t;
  bool ok = getNow(t);
  char buf[16];
  uint32_t key = 0xA7A0 ^ (ok ? t.tm_mday * 977 + t.tm_wday * 13 : 1) ^ ((bat.pct + 2) << 20) ^ (bat.charging ? 0x5A5A : 0);
  if (!useCache(CA_FACE, key)) {
  paintWall();
  for (int i = 0; i < 60; i++) {
    float a = i * 6 * DEG_TO_RAD, sa = sinf(a), ca = cosf(a);
    if (i % 5 == 0) lineAA(CX + sa * 198, CY - ca * 198, CX + sa * 216, CY - ca * 216, 5, C_TEXT, 32);
    else fillCircleAA(CX + sa * 212, CY - ca * 212, 1.6f, C_DIM, 32);
  }
  textC("12", CY - 156, F_TITLE, C_TEXT);
  textC("6", CY + 180, F_TITLE, C_TEXT);
  textAt("3", CX + 168, CY + 12, F_TITLE, C_TEXT, 1);
  textAt("9", CX - 168, CY + 12, F_TITLE, C_TEXT, 1);
  glass(CX, CY - 90, 44, 44, 44, 0, 0);
  ringAA(CX, CY - 90, 32, 4, 0xFFFF, 6);
  if (bat.pct > 0) arcAA(CX, CY - 90, 32, 4, 0, bat.pct * 3.6f, bat.charging ? C_GOOD : C_ACCENT, 32);
  if (bat.pct >= 0) snprintf(buf, sizeof(buf), "%d%%", bat.pct);
  else strcpy(buf, "USB");
  textC(buf, CY - 85, F_SMALL, C_TEXT);
  glass(CX, CY + 90, 44, 44, 44, 0, 0);
  if (ok) {
    textC(DAYS[t.tm_wday], CY + 76, F_SMALL, C_ACCENT);
    snprintf(buf, sizeof(buf), "%d", t.tm_mday);
    textC(buf, CY + 112, F_NUM2, C_TEXT);
  }
  storeCache(CA_FACE, key);
  }
  if (ok) {
    float hA = ((t.tm_hour % 12) + t.tm_min / 60.0f) * 30, mA = (t.tm_min + t.tm_sec / 60.0f) * 6;
    hand(hA, 118, 18, 11, C_TEXT);
    hand(mA, 182, 18, 7, C_TEXT);
    hand(t.tm_sec * 6.0f, 202, 40, 2.5f, C_ACCENT);
  }
  fillCircleAA(CX, CY, 10, C_TEXT, 32);
  fillCircleAA(CX, CY, 5, C_ACCENT, 32);
}

class FaceScreen : public Screen {
 public:
  int lastSec = -1;
  uint32_t lastBat = 0;
  const char *name() { return "face"; }
  bool backByEdge() { return false; }
  void enter() { lastSec = -1; }
  void resume() { lastSec = -1; }
  bool tick(uint32_t now) {
    struct tm t;
    getNow(t);
    if (t.tm_sec == lastSec) return false;
    lastSec = t.tm_sec;
    if (now - lastBat > 10000) { lastBat = now; pmuRead(); }
    return true;
  }
  void draw() {
    if (cfg.face == 1) faceAnalog();
    else faceDigital();
  }
  void onUp(int x, int y, int dx, int dy, float vx, float vy, bool tap) {
    if (tap) return;
    if (abs(dx) > abs(dy)) {
      if (dx < -60 || vx < -600) navPush(scrHub, TR_SLIDE_L, CX, CY);
      else if (dx > 60 || vx > 600) navPush(appScr[6], TR_SLIDE_R, CX, CY);
    } else if (dy > 60 && y - dy < 170) {
      navPush(scrQuick, TR_SLIDE_D, CX, CY);
    } else if (dy < -60) {
      navPush(scrHub, TR_ZOOM_IN, CX, CY);
    }
  }
  void onLong(int x, int y) {
    cfg.face = (cfg.face + 1) % 2;
    saveCfg();
    refreshFade();
  }
};

class HubScreen : public Screen {
 public:
  float rot = 0, vel = 0, rot0 = 0, prevA = 0, accA = 0, target = 0;
  bool dragging = false, anim = false, hasTarget = false, around = false;
  uint32_t lastT = 0;
  float SP = 360.0f / NAPPS;
  const char *name() { return "hub"; }
  float angOf(int x, int y) { return atan2f(x - CX, -(y - CY)) * RAD_TO_DEG; }
  int focused() {
    int k = (int)lroundf(-rot / SP);
    return ((k % NAPPS) + NAPPS) % NAPPS;
  }
  float iconAng(int k) { return k * SP + rot; }
  void iconPos(int k, int &x, int &y) {
    float a = iconAng(k) * DEG_TO_RAD;
    x = CX + (int)(sinf(a) * 178);
    y = CY - (int)(cosf(a) * 178);
  }
  void draw() {
    int f = focused();
    uint32_t tag = 0x48550000UL ^ (f + 1) ^ (wallGen << 8);
    if (bufTag[bufIdx(fb)] == tag && cacheValid(CA_HUB, 1)) {
      restoreAnnulus(caches[CA_HUB], 128, 228);  // only the icon ring moved
    } else {
      if (!useCache(CA_HUB, 1)) {
        paintWall();
        glass(CX, CY, 116, 116, 116, 0, 0);
        storeCache(CA_HUB, 1);
      }
      fillCircleAA(CX, CY - 26, 58, APPS[f].c1, 5);
      drawIcon(f, CX, CY - 26, 44);
      textC(APPS[f].name, CY + 58, F_BODY, C_TEXT);
    }
    for (int k = 0; k < NAPPS; k++) {
      int x, y;
      iconPos(k, x, y);
      if (k == f) ringAA(x, y, ICON_R + 7, 2.5f, 0xFFFF, 22);
      blitIcon(k, x, y);
    }
    drawTag = tag;
  }
  void onDown(int x, int y) {
    dragging = true;
    anim = hasTarget = false;
    vel = 0;
    rot0 = rot;
    around = hypotf(x - CX, y - CY) > 70;
    prevA = angOf(x, y);
    accA = 0;
    lastT = millis();
  }
  void onDrag(int x, int y, int dx, int dy) {
    float before = rot;
    if (around) {
      float a = angOf(x, y), d = a - prevA;
      while (d > 180) d -= 360;
      while (d < -180) d += 360;
      prevA = a;
      accA += d;
      rot = rot0 + accA;
    } else {
      rot = rot0 + dx * 0.35f;
    }
    uint32_t now = millis();
    float dt = (now - lastT) / 1000.0f;
    if (dt > 0.001f) vel = vel * 0.5f + (rot - before) / dt * 0.5f;
    lastT = now;
    dirty = true;
  }
  void onUp(int x, int y, int dx, int dy, float vx, float vy, bool tap) {
    dragging = false;
    uint32_t still = millis() - lastT;
    lastT = millis();
    if (tap) {
      vel = 0;
      for (int k = 0; k < NAPPS; k++) {
        int ix, iy;
        iconPos(k, ix, iy);
        if (hypotf(x - ix, y - iy) < 40) {
          if (k == focused()) openApp(k, ix, iy);
          else {
            float a = iconAng(k);
            a -= 360 * floorf((a + 180) / 360);
            target = rot - a;
            hasTarget = true;
            anim = true;
          }
          return;
        }
      }
      if (hypotf(x - CX, y - CY) < 116) openApp(focused(), CX, CY);
      return;
    }
    if (dy > 90 && abs(dx) < 60 && y - dy < 170) {
      navPop();
      return;
    }
    if (still > 90) vel = 0;
    anim = true;
  }
  void openApp(int k, int x, int y) { navPush(appScr[k], TR_ZOOM_IN, x, y); }
  bool tick(uint32_t t) {
    if (dragging || !anim) return false;
    float dt = Px::clampf((int32_t)(t - lastT) / 1000.0f, 0, 0.05f);
    lastT = t;
    if (!hasTarget && fabsf(vel) > 40) {
      rot += vel * dt;
      vel *= powf(0.04f, dt);
      return true;
    }
    float tgt = hasTarget ? target : roundf(rot / SP) * SP;
    float diff = tgt - rot;
    if (fabsf(diff) < 0.3f) {
      rot = tgt;
      anim = hasTarget = false;
      rot -= 360 * floorf(rot / 360);
      return true;
    }
    rot += diff * fminf(1, dt * 12);
    return true;
  }
};

class QuickScreen : public Screen {
 public:
  bool sliding = false;
  const char *name() { return "quick"; }
  float tx(int i) { return CX - 138 + i * 92; }
  bool isOn(int i) { return i == 0 ? cfg.wifi : i == 1 ? cfg.saver : i == 2 ? cfg.aod : false; }
  void glyph(int i, float cx, float cy, uint16_t col) {
    if (i == 0) drawWifiIcon(cx, cy + 8, col);
    else if (i == 1) {
      rrectStrokeAA(cx, cy + 2, 8, 13, 2.5f, 2, col, 32);
      rrectAA(cx, cy - 13, 3.5f, 1.5f, 1, col, 32);
      lineAA(cx + 2, cy - 5, cx - 3, cy + 3, 2.4f, col, 32);
      lineAA(cx - 3, cy + 3, cx + 3, cy + 2, 2.4f, col, 32);
      lineAA(cx + 3, cy + 2, cx - 2, cy + 9, 2.4f, col, 32);
    } else if (i == 2) {
      ringAA(cx, cy, 13, 2.4f, col, 32);
      lineAA(cx, cy, cx, cy - 8, 2.4f, col, 32);
      lineAA(cx, cy, cx + 6, cy + 2, 2.4f, col, 32);
    } else {
      drawGlyph(5, cx, cy + 2, 0.62f, col);
    }
  }
  void draw() {
    paintDim();
    struct tm t;
    char buf[40];
    if (getNow(t)) strftime(buf, sizeof(buf), "%H:%M", &t);
    else strcpy(buf, "--:--");
    textC(buf, CY - 116, F_TITLE, C_TEXT);
    if (bat.pct >= 0) snprintf(buf, sizeof(buf), bat.charging ? "%d%%, заряджається" : "%d%%", bat.pct);
    else strcpy(buf, "живлення USB");
    textC(buf, CY - 88, F_SMALL, C_DIM);
    static const char *L[4] = {"Wi-Fi", "Еко", "AOD", "Світло"};
    for (int i = 0; i < 4; i++) {
      bool on = isOn(i);
      glass(tx(i), CY - 30, 36, 36, 36, C_ACCENT, on ? 16 : 0);
      glyph(i, tx(i), CY - 30, on ? 0xFFFF : C_DIM);
      textAt(L[i], tx(i), CY + 24, F_SMALL, on ? C_ACCENT : C_DIM, 1);
    }
    glass(CX, CY + 72, 150, 27, 27, 0, 0);
    float f = (cfg.bright - 10) / 245.0f, w = 46 + f * (292 - 46);
    rrectAA(CX - 146 + w / 2, CY + 72, w / 2, 23, 23, C_ACCENT, 18);
    fillCircleAA(CX - 124, CY + 72, 6, C_TEXT, 32);
    for (int k = 0; k < 8; k++) {
      float a = k * 45 * DEG_TO_RAD;
      lineAA(CX - 124 + sinf(a) * 9, CY + 72 - cosf(a) * 9, CX - 124 + sinf(a) * 12, CY + 72 - cosf(a) * 12, 1.8f, C_TEXT, 32);
    }
    glass(CX, CY + 140, 76, 21, 21, 0, 0);
    textC("Налаштування", CY + 145, F_SMALL, C_TEXT);
  }
  bool inSlider(int x, int y) { return abs(y - (CY + 72)) < 34 && abs(x - CX) < 160; }
  void setFromX(int x) {
    float f = Px::clampf((x - (CX - 140)) / 280.0f, 0, 1);
    cfg.bright = 10 + (int)(f * 245);
    dirty = true;
  }
  void onDown(int x, int y) {
    sliding = inSlider(x, y);
    if (sliding) setFromX(x);
  }
  void onDrag(int x, int y, int dx, int dy) {
    if (sliding) setFromX(x);
  }
  void onUp(int x, int y, int dx, int dy, float vx, float vy, bool tap) {
    if (sliding) {
      sliding = false;
      saveCfg();
      return;
    }
    if (tap) {
      for (int i = 0; i < 4; i++)
        if (hypotf(x - tx(i), y - (CY - 30)) < 42) {
          if (i == 0) { cfg.wifi = !cfg.wifi; applyWifi(); }
          else if (i == 1) { cfg.saver = !cfg.saver; applyWifi(); }
          else if (i == 2) cfg.aod = !cfg.aod;
          else { navPush(appScr[5], TR_ZOOM_IN, x, y); return; }
          saveCfg();
          dirty = true;
          return;
        }
      if (abs(y - (CY + 140)) < 26 && abs(x - CX) < 90) navPush(appScr[0], TR_ZOOM_IN, x, y);
      return;
    }
    if (dy < -50 || vy < -500) navPop();
  }
};

// Gear-style curved list with momentum scrolling
class ListScreen : public Screen {
 public:
  float scroll = 0, vel = 0, scroll0 = 0;
  bool dragging = false, anim = false;
  uint32_t lastT = 0;
  const int SPACING = 74;
  virtual int count() = 0;
  virtual String title(int i) = 0;
  virtual String sub(int i) { return ""; }
  virtual void activate(int i, int x, int y) {}
  virtual const char *header() { return ""; }
  void enter() {
    scroll = 0;
    vel = 0;
    anim = dragging = false;
  }
  float maxScroll() { return (float)Px::imax(0, (count() - 1) * SPACING); }
  void draw() {
    if (!useCache(CA_LIST, 1)) {
      paintDim();
      glass(CX, CY, 168, 33, 33, 0, 0);
      storeCache(CA_LIST, 1);
    }
    int n = count();
    for (int i = 0; i < n; i++) {
      float y = CY + i * SPACING - scroll;
      float dist = fabsf(y - CY);
      if (dist > 245) continue;
      float k = dist / 230.0f;
      int fade = (int)(Px::clampf(1 - k * k, 0, 1) * 32);
      String s = sub(i), t = title(i);
      if (s.length()) {
        textC(t.c_str(), (int)y - 1, F_BODY, Px::mix(C_TEXT, 0, fade));
        textC(s.c_str(), (int)y + 19, F_SMALL, Px::mix(C_ACCENT, 0, fade));
      } else {
        textC(t.c_str(), (int)y + 7, F_BODY, Px::mix(C_TEXT, 0, fade));
      }
    }
    const char *hd = header();
    if (hd[0] && scroll < 60) textC(hd, 56, F_SMALL, Px::mix(C_DIM, 0, (int)((1 - scroll / 60) * 32)));
    float mx = maxScroll();
    if (mx > 0) {
      arcAA(CX, CY, 222, 3, 62, 118, 0xFFFF, 6);
      float a = 62 + Px::clampf(scroll / mx, 0, 1) * 44;
      arcAA(CX, CY, 222, 4, a, a + 12, C_DIM, 32);
    }
  }
  void onDown(int x, int y) {
    dragging = true;
    anim = false;
    vel = 0;
    scroll0 = scroll;
  }
  void onDrag(int x, int y, int dx, int dy) {
    if (abs(dx) > abs(dy) * 1.4f && abs(dx) > 40) return;  // horizontal: probably a back swipe
    float s = scroll0 - dy, mx = maxScroll();
    if (s < 0) s *= 0.35f;
    else if (s > mx) s = mx + (s - mx) * 0.35f;
    scroll = s;
    dirty = true;
  }
  void onUp(int x, int y, int dx, int dy, float vx, float vy, bool tap) {
    dragging = false;
    lastT = millis();
    if (tap) {
      int idx = (int)lroundf((y - CY + scroll) / SPACING);
      if (idx >= 0 && idx < count() && fabsf(CY + idx * SPACING - scroll - y) < 36) activate(idx, x, y);
      return;
    }
    if (trySwipeBack(dx, dy)) return;
    vel = -vy;
    anim = true;
  }
  bool tick(uint32_t now) {
    if (dragging || !anim) { lastT = now; return false; }
    float dt = Px::clampf((int32_t)(now - lastT) / 1000.0f, 0, 0.05f);
    lastT = now;
    float mx = maxScroll();
    if (scroll < 0 || scroll > mx) {
      float tgt = scroll < 0 ? 0 : mx;
      scroll += (tgt - scroll) * fminf(1, dt * 14);
      vel = 0;
      if (fabsf(tgt - scroll) < 0.5f) { scroll = tgt; anim = false; }
      return true;
    }
    if (fabsf(vel) > 60) {
      scroll += vel * dt;
      vel *= powf(0.05f, dt);
      return true;
    }
    float tgt = Px::clampf(roundf(scroll / SPACING) * SPACING, 0, mx);
    scroll += (tgt - scroll) * fminf(1, dt * 14);
    if (fabsf(tgt - scroll) < 0.5f) { scroll = tgt; anim = false; }
    return true;
  }
};

class PickerScreen : public Screen {
 public:
  const char *ttl = "", *unit = "";
  int vmin = 0, vmax = 100, val = 50;
  void (*cb)(int) = nullptr;
  bool dragging = false;
  const char *name() { return "picker"; }
  bool backByEdge() { return false; }
  void configure(const char *t, const char *u, int mn, int mx, int v, void (*f)(int)) {
    ttl = t; unit = u; vmin = mn; vmax = mx; val = v; cb = f;
  }
  float frac() { return (val - vmin) / (float)(vmax - vmin); }
  void draw() {
    if (!useCache(CA_PICKER, 1)) {
      paintDim();
      arcAA(CX, CY, 196, 26, 210, 510, 0xFFFF, 4);
      glass(CX, CY + 105, 62, 23, 23, 0, 0);
      storeCache(CA_PICKER, 1);
    }
    float a1 = 210 + frac() * 300;
    arcAA(CX, CY, 196, 26, 210, a1 + 0.01f, C_ACCENT, 32);
    float ra = a1 * DEG_TO_RAD;
    fillCircleAA(CX + sinf(ra) * 196, CY - cosf(ra) * 196, 15, 0xFFFF, 32);
    textC(ttl, CY - 70, F_BODY, C_DIM);
    char b[12];
    snprintf(b, sizeof(b), "%d", val);
    int w1 = textW(b, F_NUM), w2 = textW(unit, F_BODY), x = CX - (w1 + 6 + w2) / 2;
    textAt(b, x, CY + 25, F_NUM, C_TEXT, 0);
    textAt(unit, x + w1 + 6, CY + 25, F_BODY, C_DIM, 0);
    textC("Готово", CY + 112, F_BODY, C_TEXT);
  }
  void setFromXY(int x, int y) {
    float ang = atan2f(x - CX, -(y - CY)) * RAD_TO_DEG;
    if (ang < 0) ang += 360;
    float rel = ang - 210;
    if (rel < 0) rel += 360;
    if (rel > 300) rel = rel > 330 ? 0 : 300;
    int v = vmin + (int)lroundf(rel / 300 * (vmax - vmin));
    if (v != val) {
      val = v;
      if (cb) cb(val);
      dirty = true;
    }
  }
  void onDown(int x, int y) {
    dragging = hypotf(x - CX, y - CY) > 120;
    if (dragging) setFromXY(x, y);
  }
  void onDrag(int x, int y, int dx, int dy) {
    if (dragging) setFromXY(x, y);
  }
  void onUp(int x, int y, int dx, int dy, float vx, float vy, bool tap) {
    if (dragging) { dragging = false; saveCfg(); return; }
    if (tap && hypotf(x - CX, y - CY) < 130) { saveCfg(); navPop(); return; }
    if (!tap) trySwipeBack(dx, dy);
  }
};

String onOff(bool v) { return v ? "увімкнено" : "вимкнено"; }
void setBrightPct(int v) { cfg.bright = Px::imax(10, v * 255 / 100); }

class SettingsScreen : public ListScreen {
 public:
  const char *name() { return "settings"; }
  const char *header() { return "Налаштування"; }
  int count() { return 12; }
  String title(int i) {
    static const char *T[12] = {"Яскравість", "Вимкнення екрана", "Завжди на екрані", "Циферблат", "Шпалери", "Wi-Fi",
                                "Налаштувати Wi-Fi", "Економія енергії", "Анімації", "Автоповорот", "Про пристрій", "Перезавантажити"};
    return T[i];
  }
  String sub(int i) {
    switch (i) {
      case 0: return String(cfg.bright * 100 / 255) + "%";
      case 1: return cfg.timeout < 60 ? String(cfg.timeout) + " с" : String(cfg.timeout / 60) + " хв";
      case 2: return onOff(cfg.aod);
      case 3: return cfg.face ? "аналоговий" : "цифровий";
      case 4: return WALL_NAMES[cfg.wallId];
      case 5: return !cfg.wifi ? String("вимкнено") : (WiFi.status() == WL_CONNECTED ? WiFi.SSID() : String("немає з'єднання"));
      case 6: return "через телефон";
      case 7: return cfg.saver ? "Wi-Fi спить з екраном" : "вимкнено";
      case 8: return onOff(cfg.anim);
      case 9: return cfg.autorot ? "за нахилом" : "вимкнено";
      case 10: return "версія " FW_VERSION;
      default: return "";
    }
  }
  void activate(int i, int x, int y) {
    switch (i) {
      case 0:
        ((PickerScreen *)scrPicker)->configure("Яскравість", "%", 4, 100, cfg.bright * 100 / 255, setBrightPct);
        navPush(scrPicker, TR_ZOOM_IN, x, y);
        return;
      case 1: {
        static const uint16_t T[5] = {10, 15, 30, 60, 300};
        int k = 0;
        while (k < 5 && T[k] != cfg.timeout) k++;
        cfg.timeout = T[(k + 1) % 5];
        break;
      }
      case 2: cfg.aod = !cfg.aod; break;
      case 3: cfg.face ^= 1; break;
      case 4:
        cfg.wallId = (cfg.wallId + 1) % 4;
        makeWallpaper(cfg.wallId);
        break;
      case 5: cfg.wifi = !cfg.wifi; applyWifi(); break;
      case 6: navPush(scrWifi, TR_SLIDE_L, x, y); return;
      case 7: cfg.saver = !cfg.saver; break;
      case 8: cfg.anim = !cfg.anim; break;
      case 9:
        cfg.autorot = !cfg.autorot;
        if (!cfg.autorot) dispAng = 0;
        break;
      case 10: navPush(scrAbout, TR_SLIDE_L, x, y); return;
      case 11:
        showScreen("Перезапуск", "", C_ACCENT);
        delay(300);
        ESP.restart();
    }
    saveCfg();
    dirty = true;
  }
};

String sdCardInfo() {
  uint8_t t = SD_MMC.cardType();
  if (t == CARD_NONE) return "немає карти";
  const char *kind = t == CARD_SDHC ? "SDHC" : t == CARD_SD ? "SD" : t == CARD_MMC ? "MMC" : "?";
  return String(kind) + " " + String((double)SD_MMC.cardSize() / 1073741824.0, 1) + " ГБ";
}

class AboutScreen : public ListScreen {
 public:
  uint32_t lastRefresh = 0;
  const char *name() { return "about"; }
  const char *header() { return "Про пристрій"; }
  int count() { return 10; }
  String title(int i) {
    static const char *T[10] = {"Версія", "Оновлення", "IP-адреса", "Wi-Fi", "Батарея", "Карта пам'яті", "Вільна пам'ять", "Час роботи", "Екран", "Назва"};
    return T[i];
  }
  String sub(int i) {
    char b[48];
    switch (i) {
      case 0: return FW_VERSION;
      case 1: return updMsg;
      case 2: return WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : String("-");
      case 3:
        if (WiFi.status() != WL_CONNECTED) return cfg.wifi ? "немає з'єднання" : "вимкнено";
        snprintf(b, sizeof(b), "%s, %d dBm", WiFi.SSID().c_str(), (int)WiFi.RSSI());
        return b;
      case 4:
        if (!bat.present) return "немає, живлення USB";
        snprintf(b, sizeof(b), "%d%%, %.2f В%s", bat.pct, bat.mv / 1000.0f, bat.charging ? ", заряд" : "");
        return b;
      case 5: return sdOk ? sdCardInfo() : String("не змонтована");
      case 6:
        snprintf(b, sizeof(b), "RAM %u КБ, PSRAM %u КБ", (unsigned)(ESP.getFreeHeap() / 1024), (unsigned)(ESP.getFreePsram() / 1024));
        return b;
      case 7: {
        uint32_t s = millis() / 1000;
        snprintf(b, sizeof(b), "%u год %u хв", (unsigned)(s / 3600), (unsigned)(s / 60 % 60));
        return b;
      }
      case 8:
        snprintf(b, sizeof(b), "%u fps, кадр %u мс", (unsigned)fps, (unsigned)(flushUs / 1000));
        return b;
      default: return devId;
    }
  }
  void activate(int i, int x, int y) {
    if (i == 1) {
      updNow = true;
      updMsg = "перевіряю...";
      dirty = true;
    }
  }
  bool tick(uint32_t now) {
    bool r = ListScreen::tick(now);
    if (now - lastRefresh > 1000) {
      lastRefresh = now;
      pmuRead();
      r = true;
    }
    return r;
  }
};

class MsgsScreen : public ListScreen {
 public:
  const char *name() { return "messages"; }
  const char *header() { return "Повідомлення"; }
  int count() { return Px::imax(1, msgCount); }
  String title(int i) {
    if (!msgCount) return "Немає повідомлень";
    String t = msgs[i].text;
    t.replace("\n", " ");
    if (utf8Len(t) > 20) {
      int n = 0;
      size_t k = 0;
      for (; k < t.length(); k++)
        if ((t[k] & 0xC0) != 0x80 && ++n > 19) break;
      t = t.substring(0, k) + "...";
    }
    return t;
  }
  String sub(int i) {
    if (!msgCount) return "надішли з веб-сторінки";
    struct tm t;
    localtime_r(&msgs[i].at, &t);
    char b[40];
    if (msgs[i].at > 1700000000) snprintf(b, sizeof(b), "%02d:%02d %s", t.tm_hour, t.tm_min, msgs[i].from.c_str());
    else snprintf(b, sizeof(b), "%s", msgs[i].from.c_str());
    return b;
  }
  void activate(int i, int x, int y);
};

class MsgViewScreen : public Screen {
 public:
  int idx = 0;
  const char *name() { return "message"; }
  void draw() {
    if (!useCache(CA_MSG, 1)) {
      paintWall();
      glass(CX, CY, 196, 196, 196, 0, 0);
      storeCache(CA_MSG, 1);
    }
    if (idx >= msgCount) {
      textC("Немає повідомлень", CY, F_BODY, C_DIM);
      return;
    }
    Msg &m = msgs[idx];
    if (m.from.length()) textC(m.from.c_str(), CY - 128, F_SMALL, C_ACCENT);
    String lines[8];
    int n = wrapText(m.text, lines, 8, 22);
    int y0 = CY - (n * 26) / 2 + 18;
    for (int i = 0; i < n; i++) textC(lines[i].c_str(), y0 + i * 26, F_BODY, C_TEXT);
  }
  void onUp(int x, int y, int dx, int dy, float vx, float vy, bool tap) {
    if (tap) navPop();
    else trySwipeBack(dx, dy);
  }
};

void MsgsScreen::activate(int i, int x, int y) {
  if (!msgCount) return;
  ((MsgViewScreen *)scrMsgView)->idx = i;
  navPush(scrMsgView, TR_ZOOM_IN, x, y);
}

void addMessage(const String &text, const String &from) {
  for (int i = 9; i > 0; i--) msgs[i] = msgs[i - 1];
  msgs[0].text = text;
  msgs[0].from = from;
  msgs[0].at = time(nullptr);
  if (msgCount < 10) msgCount++;
  wakeScreen();
  ((MsgViewScreen *)scrMsgView)->idx = 0;
  if (top() == scrMsgView) dirty = true;
  else navPush(scrMsgView, TR_ZOOM_IN, CX, 60);
}

class StopwatchScreen : public Screen {
 public:
  bool running = false;
  uint32_t t0 = 0, acc = 0, lastDraw = 0;
  const char *name() { return "stopwatch"; }
  uint32_t elapsed() { return acc + (running ? millis() - t0 : 0); }
  bool keepAwake() { return running; }
  void draw() {
    if (!useCache(CA_SW, 1)) {
      paintDim();
      for (int i = 0; i < 60; i++) {
        float a = i * 6 * DEG_TO_RAD;
        fillCircleAA(CX + sinf(a) * 206, CY - cosf(a) * 206, i % 5 ? 1.4f : 2.6f, C_FAINT, 32);
      }
      glass(CX - 64, CY + 128, 34, 34, 34, 0, 0);
      glass(CX + 64, CY + 128, 34, 34, 34, C_ACCENT, 10);
      storeCache(CA_SW, 1);
    }
    uint32_t e = elapsed();
    if (e) arcAA(CX, CY, 206, 6, 0, fmaxf((e % 60000) * 0.006f, 0.5f), C_ACCENT, 32);
    char b[16];
    snprintf(b, sizeof(b), "%02u:%02u", (unsigned)(e / 60000), (unsigned)(e / 1000 % 60));
    textC(b, CY + 10, F_NUM, C_TEXT);
    snprintf(b, sizeof(b), "%02u", (unsigned)(e / 10 % 100));
    textC(b, CY + 56, F_NUM2, C_DIM);
    rrectAA(CX - 64, CY + 128, 9, 9, 2, C_TEXT, 32);
    if (running) {
      rrectAA(CX + 57, CY + 128, 3.5f, 11, 1.5f, 0xFFFF, 32);
      rrectAA(CX + 71, CY + 128, 3.5f, 11, 1.5f, 0xFFFF, 32);
    } else {
      gfx->fillTriangle(CX + 57, CY + 115, CX + 57, CY + 141, CX + 78, CY + 128, 0xFFFF);
    }
    textC("Секундомір", CY - 70, F_SMALL, C_DIM);
  }
  bool tick(uint32_t now) {
    if (running && now - lastDraw >= 50) {
      lastDraw = now;
      return true;
    }
    return false;
  }
  void onUp(int x, int y, int dx, int dy, float vx, float vy, bool tap) {
    if (!tap) { trySwipeBack(dx, dy); return; }
    if (hypotf(x - (CX - 64), y - (CY + 128)) < 44) {
      running = false;
      acc = 0;
    } else if (hypotf(x - (CX + 64), y - (CY + 128)) < 44 || hypotf(x - CX, y - CY) < 110) {
      if (running) { acc += millis() - t0; running = false; }
      else { t0 = millis(); running = true; }
    }
    dirty = true;
  }
};

class TimerScreen : public Screen {
 public:
  bool dragging = false;
  uint32_t lastDraw = 0;
  const char *name() { return "timer"; }
  bool keepAwake() { return tmr.done; }
  bool setting() { return !tmr.running && tmr.remain == 0; }
  uint32_t remaining() {
    if (tmr.running) return (int32_t)(tmr.endAt - millis()) > 0 ? tmr.endAt - millis() : 0;
    return tmr.remain ? tmr.remain : (uint32_t)tmr.setMin * 60000;
  }
  void draw() {
    if (tmr.done) {
      bool ph = (millis() / 400) % 2;
      gfx->fillScreen(ph ? C_ACCENT : 0);
      textC("Час!", CY + 12, F_TITLE, ph ? 0 : C_ACCENT);
      textC("торкнись, щоб зупинити", CY + 52, F_SMALL, ph ? 0 : C_DIM);
      return;
    }
    if (!useCache(CA_TIMER, 1)) {
      paintDim();
      ringAA(CX, CY, 200, 18, 0xFFFF, 4);
      glass(CX, CY + 122, 32, 32, 32, C_ACCENT, 10);
      storeCache(CA_TIMER, 1);
    }
    char b[16];
    uint32_t rem = remaining();
    if (setting()) {
      float a = tmr.setMin * 6.0f;
      arcAA(CX, CY, 200, 18, 0, a, C_ACCENT, 32);
      fillCircleAA(CX + sinf(a * DEG_TO_RAD) * 200, CY - cosf(a * DEG_TO_RAD) * 200, 13, 0xFFFF, 32);
      textC("крути коло", CY - 62, F_SMALL, C_DIM);
    } else {
      float total = tmr.setMin * 60000.0f;
      arcAA(CX, CY, 200, 18, 0, fmaxf(0.5f, rem / total * 360), C_ACCENT, 32);
      textC(tmr.running ? "залишилось" : "пауза, утримуй щоб скинути", CY - 62, F_SMALL, C_DIM);
    }
    uint32_t s = (rem + 999) / 1000;
    snprintf(b, sizeof(b), "%02u:%02u", (unsigned)(s / 60), (unsigned)(s % 60));
    textC(b, CY + 22, F_NUM, C_TEXT);
    if (tmr.running) {
      rrectAA(CX - 7, CY + 122, 3.5f, 11, 1.5f, 0xFFFF, 32);
      rrectAA(CX + 7, CY + 122, 3.5f, 11, 1.5f, 0xFFFF, 32);
    } else {
      gfx->fillTriangle(CX - 7, CY + 109, CX - 7, CY + 135, CX + 14, CY + 122, 0xFFFF);
    }
  }
  bool tick(uint32_t now) {
    uint32_t period = tmr.done ? 400 : (tmr.running ? 250 : 0);
    if (period && now - lastDraw >= period) {
      lastDraw = now;
      return true;
    }
    return false;
  }
  void setFromXY(int x, int y) {
    float ang = atan2f(x - CX, -(y - CY)) * RAD_TO_DEG;
    if (ang < 0) ang += 360;
    int m = Px::imax(1, Px::imin(60, (int)lroundf(ang / 6)));
    if (m != tmr.setMin) { tmr.setMin = m; dirty = true; }
  }
  void onDown(int x, int y) {
    dragging = setting() && !tmr.done && hypotf(x - CX, y - CY) > 120;
    if (dragging) setFromXY(x, y);
  }
  void onDrag(int x, int y, int dx, int dy) {
    if (dragging) setFromXY(x, y);
  }
  void onUp(int x, int y, int dx, int dy, float vx, float vy, bool tap) {
    if (dragging) { dragging = false; return; }
    if (tmr.done) { tmr.done = false; dirty = true; return; }
    if (!tap) { trySwipeBack(dx, dy); return; }
    if (hypotf(x - CX, y - (CY + 122)) < 44 || hypotf(x - CX, y - CY) < 110) {
      if (tmr.running) {
        tmr.remain = remaining();
        tmr.running = false;
      } else {
        uint32_t d = tmr.remain ? tmr.remain : (uint32_t)tmr.setMin * 60000;
        tmr.endAt = millis() + d;
        tmr.running = true;
        tmr.remain = 0;
      }
      dirty = true;
    }
  }
  void onLong(int x, int y) {
    tmr.running = tmr.done = false;
    tmr.remain = 0;
    dirty = true;
  }
};

class LevelScreen : public Screen {
 public:
  float fx = 0, fy = 0;
  uint32_t last = 0;
  const char *name() { return "level"; }
  bool lockOrient() { return true; }
  bool keepAwake() { return true; }
  void enter() {
    fx = fy = 0;
    loadTilt();
  }
  bool tick(uint32_t now) {
    if (now - last < 30) return false;
    last = now;
    float ax, ay;
    if (!imuAccel(ax, ay)) return false;
    float tx = ax * uRx + ay * uRy, ty = ax * uDx + ay * uDy;
    fx += (tx - fx) * 0.25f;
    fy += (ty - fy) * 0.25f;
    return true;
  }
  void draw() {
    if (!useCache(CA_LEVEL, 1)) {
      gfx->fillScreen(0);
      ringAA(CX, CY, 70, 2, C_FAINT, 32);
      ringAA(CX, CY, 140, 2, C_FAINT, 32);
      ringAA(CX, CY, 205, 2, C_FAINT, 32);
      lineAA(CX - 205, CY, CX + 205, CY, 1.5f, C_FAINT, 32);
      lineAA(CX, CY - 205, CX, CY + 205, 1.5f, C_FAINT, 32);
      storeCache(CA_LEVEL, 1);
    }
    float px = -fx * 260, py = -fy * 260, m = hypotf(px, py);
    if (m > 175) { px *= 175 / m; py *= 175 / m; }
    float ang = asinf(Px::clampf(hypotf(fx, fy), 0, 1)) * RAD_TO_DEG;
    uint16_t col = ang < 1.0f ? C_GOOD : C_ACCENT;
    fillCircleAA(CX + px, CY + py, 32, col, 16);
    ringAA(CX + px, CY + py, 32, 2.5f, col, 32);
    fillCircleAA(CX + px - 10, CY + py - 12, 8, 0xFFFF, 10);
    char b[16];
    snprintf(b, sizeof(b), "%.1f", ang);
    textC(b, CY + 190, F_NUM2, col);
  }
};

class LightScreen : public Screen {
 public:
  int idx = 0;
  const char *name() { return "light"; }
  bool keepAwake() { return true; }
  int brightOverride() { return 255; }
  void draw() {
    static const uint16_t C[3] = {0xFFFF, RGB565(255, 196, 120), RGB565(255, 40, 30)};
    gfx->fillScreen(C[idx]);
    textC("торкнись: колір", CY + 185, F_SMALL, RGB565(110, 110, 110));
  }
  void onUp(int x, int y, int dx, int dy, float vx, float vy, bool tap) {
    if (tap) { idx = (idx + 1) % 3; dirty = true; }
    else trySwipeBack(dx, dy);
  }
};

class MazeScreen : public Screen {
 public:
  const char *name() { return "maze"; }
  bool lockOrient() { return true; }
  bool animated() { return false; }
  bool keepAwake() { return true; }
  bool handlesBoot() { return true; }
  void enter() { mazeEnter(); }
  void draw() {
    if (mazeAbort) gfx->fillScreen(0);
    drawnX = -1;
  }
  bool tick(uint32_t now) {
    if (mazeAbort) {
      mazeAbort = false;
      navHome();
      return false;
    }
    mazeLoop();
    return false;
  }
};

class WifiScreen : public Screen {
 public:
  uint32_t last = 0;
  const char *name() { return "wifi"; }
  void enter() { startPortal(); }
  void leave() { stopPortal(); }
  bool tick(uint32_t now) {
    if (now - last > 1000) { last = now; return true; }
    return false;
  }
  void draw() {
    paintDim();
    textC("Wi-Fi", CY - 118, F_TITLE, C_TEXT);
    if (!portalActive && WiFi.status() == WL_CONNECTED) {
      textC("Підключено", CY - 30, F_BODY, C_GOOD);
      textC(WiFi.SSID().c_str(), CY + 2, F_BODY, C_TEXT);
      textC(WiFi.localIP().toString().c_str(), CY + 30, F_SMALL, C_DIM);
      return;
    }
    textC("На телефоні підключись", CY - 62, F_BODY, C_TEXT);
    textC("до мережі", CY - 36, F_BODY, C_TEXT);
    glass(CX, CY + 2, textW(apName.c_str(), F_BODY) / 2 + 22, 22, 22, C_ACCENT, 8);
    textC(apName.c_str(), CY + 9, F_BODY, C_ACCENT);
    textC("і вибери свій Wi-Fi", CY + 54, F_BODY, C_TEXT);
    textC("торкнись, щоб вийти", CY + 120, F_SMALL, C_DIM);
  }
  void onUp(int x, int y, int dx, int dy, float vx, float vy, bool tap) {
    if (tap) navPop();
    else trySwipeBack(dx, dy);
  }
};

// ======================================================================
// Auto-update from GitHub Releases, staged on microSD
// ======================================================================
String updBase() { return prefs.getString("upd", UPDATE_BASE); }

bool versionNewer(const String &a, const String &b) {
  int ia = 0, ib = 0;
  for (int k = 0; k < 4; k++) {
    int ea = a.indexOf('.', ia), eb = b.indexOf('.', ib);
    long va = a.substring(ia, ea < 0 ? a.length() : ea).toInt();
    long vb = b.substring(ib, eb < 0 ? b.length() : eb).toInt();
    if (va != vb) return va > vb;
    if (ea < 0 && eb < 0) return false;
    ia = ea < 0 ? a.length() : ea + 1;
    ib = eb < 0 ? b.length() : eb + 1;
  }
  return false;
}

void updProgress(uint32_t done, uint32_t total, const char *what) {
  static int last = -1;
  int pct = total ? (int)(100.0 * done / total) : 0;
  if (pct == last) return;
  last = pct;
  gfx->fillRect(CX - 150, CY + 50, 300, 70, 0);
  rrectAA(CX, CY + 66, 150, 7, 7, C_FAINT, 32);
  if (pct > 0) rrectAA(CX - 150 + pct * 1.5f, CY + 66, pct * 1.5f, 7, 7, C_ACCENT, 32);
  textC(what, CY + 104, F_SMALL, C_DIM);
  present();
}

bool checkAndUpdate(bool force) {
  String base = updBase();
  if (!base.length()) { updMsg = "адреса оновлень не задана"; return false; }
  if (WiFi.status() != WL_CONNECTED) { updMsg = "немає Wi-Fi"; return false; }
  WiFiClientSecure tls;
  tls.setInsecure();
  HTTPClient http;
  http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  http.setTimeout(15000);
  if (!http.begin(tls, base + "version.txt")) { updMsg = "помилка адреси"; return false; }
  int code = http.GET();
  if (code != 200) { updMsg = "version.txt: HTTP " + String(code); http.end(); return false; }
  String v = http.getString();
  http.end();
  v.trim();
  int sp = v.indexOf(' ');
  String ver = sp > 0 ? v.substring(0, sp) : v;
  String md5 = sp > 0 ? v.substring(sp + 1) : "";
  md5.trim();
  if (!ver.length()) { updMsg = "порожній version.txt"; return false; }
  if (!force && !versionNewer(ver, FW_VERSION)) { updMsg = "актуальна (" + ver + ")"; return false; }
  if (!force && ver == badVersion()) { updMsg = ver + " не запустилась, чекаю нову"; return false; }

  bool wasOff = !screenOn;
  if (wasOff) { setCpuFrequencyMhz(240); panelPower(true); setBright(cfg.bright); }
  showScreen("Оновлення", "версія " + ver, C_ACCENT);
  if (!http.begin(tls, base + "esp_hub.ino.bin")) { updMsg = "помилка адреси"; dirty = true; return false; }
  code = http.GET();
  if (code != 200) { updMsg = "bin: HTTP " + String(code); http.end(); dirty = true; return false; }
  int len = http.getSize();
  WiFiClient *st = http.getStreamPtr();
  bool ok = false;
  if (sdOk) {
    if (!SD_MMC.exists("/fw")) SD_MMC.mkdir("/fw");
    File f = SD_MMC.open("/fw/new.bin", FILE_WRITE);
    if (f) {
      static uint8_t buf[4096];
      uint32_t got = 0, lastData = millis();
      while ((len < 0 || got < (uint32_t)len) && millis() - lastData < 15000) {
        size_t av = st->available();
        if (av) {
          int n = st->readBytes(buf, av < sizeof(buf) ? av : sizeof(buf));
          if (n > 0) {
            f.write(buf, n);
            got += n;
            lastData = millis();
            updProgress(got, len > 0 ? len : 1, "качаю на карту");
          }
        } else if (!http.connected()) {
          break;
        } else {
          delay(2);
        }
      }
      f.close();
      http.end();
      if (len > 0 && got != (uint32_t)len) {
        updMsg = "завантаження обірвалось";
      } else {
        File r = SD_MMC.open("/fw/new.bin");
        if (r && Update.begin(r.size())) {
          if (md5.length() == 32) Update.setMD5(md5.c_str());
          updProgress(0, 1, "записую з карти");
          size_t w = Update.writeStream(r);
          ok = (w == r.size()) && Update.end(true);
          if (!ok) updMsg = String("перевірка не пройшла: ") + Update.errorString();
        } else {
          updMsg = "не вдалося почати запис";
        }
        if (r) r.close();
      }
    } else {
      http.end();
      updMsg = "не вдалося створити файл на карті";
    }
  } else {
    if (Update.begin(len > 0 ? len : UPDATE_SIZE_UNKNOWN)) {
      if (md5.length() == 32) Update.setMD5(md5.c_str());
      updProgress(0, 1, "записую");
      size_t w = Update.writeStream(*st);
      ok = (len < 0 || w == (size_t)len) && Update.end(true);
      if (!ok) updMsg = String("помилка: ") + Update.errorString();
    } else {
      updMsg = "не вдалося почати запис";
    }
    http.end();
  }
  if (ok) {
    showScreen("Готово", "версія " + ver + ", перезапуск...", C_GOOD);
    delay(1000);
    ESP.restart();
  }
  if (wasOff) { screenOn = true; sleepScreen(); }
  dirty = true;
  return false;
}

bool rollbackFirmware() {
  const esp_partition_t *other = esp_ota_get_next_update_partition(NULL);
  if (!other) return false;
  return esp_ota_set_boot_partition(other) == ESP_OK;
}

// ======================================================================
// Web page: live screen with touch, settings, updates
// ======================================================================
const char INDEX_HTML[] PROGMEM = R"HTML(<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>EspHub</title>
<style>body{background:#0e1015;color:#e6e6ee;font-family:Segoe UI,sans-serif;margin:0;padding:20px;display:flex;gap:28px;flex-wrap:wrap}
#scr{border-radius:50%;background:#000;width:466px;height:466px;box-shadow:0 0 0 6px #22252e;cursor:pointer;touch-action:none}
.p{min-width:320px;max-width:420px}button,input,select{background:#262a36;color:#e6e6ee;border:0;border-radius:8px;padding:8px 12px;margin:3px 0;font-size:14px}
button:hover{background:#323746}.a{background:#46e1c8;color:#0b0d12}h1{margin:0 0 6px}#st{color:#9aa0b5;white-space:pre-line;margin-bottom:12px}
progress{width:100%;height:14px}label{display:block;margin-top:14px;color:#9aa0b5}</style></head><body>
<canvas id="scr" width="466" height="466"></canvas>
<div class="p"><h1 id="nm">EspHub</h1><div id="st">...</div>
<label><input type="checkbox" id="live" checked> live екран (<span id="fps">-</span>) — клікай і свайпай мишкою</label>
<button onclick="go('/btn?b=pwr')">Кнопка PWR</button> <button onclick="go('/btn?b=back')">Назад</button>
<button onclick="go('/settime?t='+Math.floor(Date.now()/1000))">Час з ПК</button>
<label>Повідомлення на екран</label><input id="tx" style="width:70%" placeholder="Привіт!"><button onclick="go('/text?t='+encodeURIComponent(tx.value))">Надіслати</button>
<label>Яскравість</label><input type="range" min="10" max="255" id="br" onchange="go('/bright?v='+this.value)" style="width:100%">
<label>microSD</label><button onclick="sdm('/sdmount')">Перевірити карту</button><div id="sdr"></div>
<label>Автооновлення</label><div id="up" style="color:#9aa0b5"></div><button onclick="sdm('/checkupdate')">Перевірити зараз</button>
<label>Оновити прошивку (.bin)</label><input type="file" id="fw" accept=".bin"><input id="pw" type="password" placeholder="пароль" style="width:110px">
<button class="a" onclick="upd()">Залити</button><progress id="pr" value="0" max="100"></progress><div id="um"></div></div>
<script>
const cv=document.getElementById('scr'),c=cv.getContext('2d'),img=c.createImageData(466,466);let t0=performance.now(),n=0,md=null;
function sdm(u){sdr.textContent='зачекай...';fetch(u).then(r=>r.text()).then(t=>{sdr.textContent=t;stat()})}
function go(u){fetch(u).then(()=>setTimeout(stat,300))}
function pos(e){const r=cv.getBoundingClientRect();return{x:Math.round((e.clientX-r.left)*466/r.width),y:Math.round((e.clientY-r.top)*466/r.height)}}
cv.onpointerdown=e=>{md=pos(e);md.t=Date.now()};
cv.onpointerup=e=>{if(!md)return;const p=pos(e),dt=Date.now()-md.t;
if(Math.hypot(p.x-md.x,p.y-md.y)<10)go(dt>600?`/long?x=${p.x}&y=${p.y}`:`/tap?x=${p.x}&y=${p.y}`);
else go(`/swipe?x0=${md.x}&y0=${md.y}&x1=${p.x}&y1=${p.y}&ms=${Math.max(120,Math.min(700,dt))}`);md=null};
async function stat(){try{const s=await (await fetch('/status')).json();nm.textContent=s.name;
st.textContent=`fw ${s.fw}  екран: ${s.screen}${s.on?'':' (вимкнено)'}\nWi-Fi ${s.ssid} ${s.rssi} dBm  ${s.fps} fps\n`+(s.bat.present?`батарея ${s.bat.pct}% ${(s.bat.mv/1000).toFixed(2)} В${s.bat.chg?' заряджається':''}`:'батарея не підключена')+`\nmicroSD: ${s.sd.ok?'працює':'не змонтована'} (${s.sd.card})\nсенсор: ${s.touch.ok?'є':'немає'}  RTC: ${s.rtc?'є':'немає'}`;br.value=s.bright;up.textContent=(s.upd||'адреса не задана')+' — '+s.updmsg}catch(e){st.textContent='немає звʼязку'}}
async function frame(){if(live.checked){try{const b=new Uint8Array(await (await fetch('/screen.raw')).arrayBuffer()),d=img.data;
for(let i=0,j=0;i<b.length;i+=2,j+=4){const v=b[i]|(b[i+1]<<8);d[j]=(v>>8)&248;d[j+1]=(v>>3)&252;d[j+2]=(v<<3)&248;d[j+3]=255}
c.putImageData(img,0,0);n++;const t=performance.now();if(t-t0>2000){fps.textContent=(n*1000/(t-t0)).toFixed(1)+' fps';n=0;t0=t}}catch(e){}}setTimeout(frame,150)}
function upd(){const f=fw.files[0];if(!f)return;const x=new XMLHttpRequest(),d=new FormData();d.append('f',f);
x.upload.onprogress=e=>pr.value=e.loaded*100/e.total;x.onload=()=>{um.textContent=x.responseText;setTimeout(stat,8000)};
x.open('POST','/update?p='+encodeURIComponent(pw.value));x.send(d);um.textContent='заливаю...'}
stat();setInterval(stat,4000);frame();</script></body></html>)HTML";

bool sdMount(bool formatIfNeeded) {
  SD_MMC.end();
  SD_MMC.setPins(SD_CLK, SD_CMD, SD_D0);
  return SD_MMC.begin("/sdcard", true, formatIfNeeded);
}

String statusJson() {
  pmuRead();
  JsonDocument d;
  d["online"] = true;
  d["id"] = devId;
  d["name"] = devName;
  d["fw"] = FW_VERSION;
  d["screen"] = top()->name();
  d["on"] = screenOn;
  d["fps"] = fps;
  d["flush_ms"] = flushUs / 1000.0;
  d["draw_ms"] = drawUs / 1000.0;
  d["spi"] = prefs.getUChar("spi", 40);
  d["drv"] = ownDrv ? "own" : "lib";
  d["angle"] = dispAng * RAD_TO_DEG;
  d["bright"] = cfg.bright;
  d["rssi"] = WiFi.RSSI();
  d["ip"] = WiFi.localIP().toString();
  d["ssid"] = WiFi.SSID();
  d["up"] = millis() / 1000;
  d["time"] = (uint32_t)time(nullptr);
  d["rtc"] = rtcOk;
  d["heap"] = ESP.getFreeHeap();
  d["psram"] = ESP.getFreePsram();
  d["bad"] = badVersion();
  JsonObject b = d["bat"].to<JsonObject>();
  b["present"] = bat.present;
  b["pct"] = bat.pct;
  b["mv"] = bat.mv;
  b["chg"] = bat.charging;
  b["usb"] = bat.usb;
  JsonObject t = d["touch"].to<JsonObject>();
  t["ok"] = tpOk;
  t["down"] = tpDown;
  t["x"] = tpX;
  t["y"] = tpY;
  t["rx"] = tpRawX;
  t["ry"] = tpRawY;
  JsonObject s = d["sd"].to<JsonObject>();
  s["ok"] = sdOk;
  s["card"] = sdCardInfo();
  if (sdOk) {
    s["total"] = (double)SD_MMC.totalBytes();
    s["used"] = (double)SD_MMC.usedBytes();
  }
  d["upd"] = updBase();
  d["updmsg"] = updMsg;
  String out;
  serializeJson(d, out);
  return out;
}

void sendFrame(bool bmp) {
  static uint8_t rows[W * 2 * 8];
  const uint32_t img = W * H * 2, off = 66;
  if (bmp) {
    uint8_t hd[66] = {0};
    auto put32 = [&](int i, uint32_t v) { hd[i] = v; hd[i + 1] = v >> 8; hd[i + 2] = v >> 16; hd[i + 3] = v >> 24; };
    hd[0] = 'B'; hd[1] = 'M';
    put32(2, off + img); put32(10, off); put32(14, 40); put32(18, W); put32(22, (uint32_t)(-H));
    hd[26] = 1; hd[28] = 16; put32(30, 3); put32(34, img); put32(38, 2835); put32(42, 2835);
    put32(54, 0xF800); put32(58, 0x07E0); put32(62, 0x001F);
    web.setContentLength(off + img);
    web.send(200, "image/bmp", "");
    web.sendContent((const char *)hd, off);
  } else {
    web.setContentLength(img);
    web.send(200, "application/octet-stream", "");
  }
  bool ball = (top() == appScr[1] && drawnX >= 0);
  for (int y0 = 0; y0 < H; y0 += 8) {
    int nr = Px::imin(8, H - y0);
    memcpy(rows, &shown[y0 * W], nr * W * 2);
    if (ball) {
      uint16_t *r16 = (uint16_t *)rows;
      for (int sy = 0; sy < BALL_D; sy++) {
        int y = drawnY - BALL_R + sy;
        if (y < y0 || y >= y0 + nr) continue;
        for (int sx = 0; sx < BALL_D; sx++) {
          int x = drawnX - BALL_R + sx;
          if (x < 0 || x >= W || !ballAlpha[sy * BALL_D + sx]) continue;
          r16[(y - y0) * W + x] = ballSprite[sy * BALL_D + sx];
        }
      }
    }
    web.sendContent((const char *)rows, nr * W * 2);
  }
}

bool passOk() {
  if (web.arg("p") == OTA_PASS) return true;
  web.send(403, "text/plain", "Невірний пароль");
  return false;
}
void openByKey(const String &k) {
  wakeScreen();
  if (k == "home" || k == "face") { navHome(); return; }
  if (k == "hub") { navHome(); navPush(scrHub, TR_NONE, CX, CY); return; }
  if (k == "quick") { navHome(); navPush(scrQuick, TR_NONE, CX, CY); return; }
  for (int i = 0; i < NAPPS; i++)
    if (k == APPS[i].key) {
      if (top() == appScr[i]) return;
      navPush(appScr[i], TR_ZOOM_IN, CX, CY);
    }
}

void webSetup() {
  web.on("/", []() { web.send_P(200, "text/html", INDEX_HTML); });
  web.on("/status", []() { web.send(200, "application/json", statusJson()); });
  web.on("/screen.raw", []() { sendFrame(false); });
  web.on("/screen.bmp", []() { sendFrame(true); });
  web.on("/tap", []() { simStart(web.arg("x").toInt(), web.arg("y").toInt(), web.arg("x").toInt(), web.arg("y").toInt(), 0, 60); web.send(200, "text/plain", "ok"); });
  web.on("/long", []() { simStart(web.arg("x").toInt(), web.arg("y").toInt(), web.arg("x").toInt(), web.arg("y").toInt(), 0, 900); web.send(200, "text/plain", "ok"); });
  web.on("/swipe", []() {
    int ms = web.hasArg("ms") ? web.arg("ms").toInt() : 220;
    simStart(web.arg("x0").toInt(), web.arg("y0").toInt(), web.arg("x1").toInt(), web.arg("y1").toInt(), Px::imax(40, ms), 30);
    web.send(200, "text/plain", "ok");
  });
  web.on("/btn", []() {
    if (web.arg("b") == "pwr") onPwr();
    else onBack();
    web.send(200, "text/plain", "ok");
  });
  web.on("/bench", []() {
    wakeScreen();
    waitFlush();
    JsonDocument d;
    uint32_t t = micros();
    memcpy(snap, wall, NPIX * 2);
    d["memcpy"] = (micros() - t) / 1000.0;
    t = micros();
    for (int k = 0; k < 8; k++) blitIcon(k, 60 + k * 45, CY);
    d["icons8"] = (micros() - t) / 1000.0;
    t = micros();
    drawIcon(0, CX, CY, 44);
    d["bigicon"] = (micros() - t) / 1000.0;
    t = micros();
    glass(CX, CY, 116, 116, 116, 0, 0);
    d["glass116"] = (micros() - t) / 1000.0;
    t = micros();
    ringAA(CX, CY, 221, 2, 0xFFFF, 5);
    d["ring"] = (micros() - t) / 1000.0;
    t = micros();
    fillCircleAA(CX, CY, 58, 0xFFFF, 5);
    d["circle58"] = (micros() - t) / 1000.0;
    t = micros();
    textC("Налаштування", CY, F_BODY, C_TEXT);
    d["text"] = (micros() - t) / 1000.0;
    t = micros();
    textC("12:34", CY, F_TIME, C_TEXT);
    d["bigtext"] = (micros() - t) / 1000.0;
    t = micros();
    for (int i = 0; i < NPIX; i++) fb[i] = Px::mix(snap[i], fb[i], 16);
    d["fade"] = (micros() - t) / 1000.0;
    bool keep = flushBE;
    flushBE = false;
    t = micros();
    present();
    d["flush"] = (micros() - t) / 1000.0;
    flushBE = true;
    t = micros();
    present();
    d["flush_be"] = (micros() - t) / 1000.0;
    flushBE = keep;
    t = micros();
    restoreAnnulus(wall, 128, 228);
    d["annulus"] = (micros() - t) / 1000.0;
    dirty = true;
    String out;
    serializeJson(d, out);
    web.send(200, "application/json", out);
  });
  web.on("/wake", []() { wakeScreen(); web.send(200, "text/plain", "ok"); });
  web.on("/app", []() { openByKey(web.arg("name")); web.send(200, "text/plain", "ok"); });
  web.on("/text", []() {
    addMessage(web.arg("t"), web.hasArg("from") ? web.arg("from") : String("веб"));
    web.send(200, "text/plain", "ok");
  });
  web.on("/bright", []() {
    cfg.bright = Px::imin(255, Px::imax(10, web.arg("v").toInt()));
    saveCfg();
    wakeScreen();
    web.send(200, "text/plain", "ok");
  });
  web.on("/settime", []() {
    long t = web.arg("t").toInt();
    if (t > 1700000000) setClock((time_t)t);
    web.send(200, "text/plain", t > 1700000000 ? "OK" : "bad time");
  });
  web.on("/cfg", []() {
    if (web.hasArg("face")) cfg.face = web.arg("face").toInt() % 2;
    if (web.hasArg("wall")) { cfg.wallId = web.arg("wall").toInt() % 4; makeWallpaper(cfg.wallId); }
    if (web.hasArg("timeout")) cfg.timeout = Px::imax(5, web.arg("timeout").toInt());
    if (web.hasArg("aod")) cfg.aod = web.arg("aod").toInt();
    if (web.hasArg("anim")) cfg.anim = web.arg("anim").toInt();
    if (web.hasArg("saver")) cfg.saver = web.arg("saver").toInt();
    if (web.hasArg("tswap")) cfg.tswap = web.arg("tswap").toInt();
    if (web.hasArg("tfx")) cfg.tfx = web.arg("tfx").toInt();
    if (web.hasArg("tfy")) cfg.tfy = web.arg("tfy").toInt();
    if (web.hasArg("autorot")) { cfg.autorot = web.arg("autorot").toInt(); if (!cfg.autorot) dispAng = 0; }
    if (web.hasArg("drv")) prefs.putUChar("drv", web.arg("drv").toInt() ? 1 : 0);
    if (web.hasArg("be")) { flushBE = web.arg("be").toInt(); prefs.putBool("flushbe", flushBE); }
    if (web.hasArg("spi")) prefs.putUChar("spi", Px::imin(80, Px::imax(20, web.arg("spi").toInt())));
    saveCfg();
    dirty = true;
    web.send(200, "text/plain", "ok");
  });
  web.on("/checkupdate", []() {
    web.send(200, "text/plain", "перевіряю...");
    updForce = web.hasArg("force");
    updNow = true;
  });
  web.on("/seturl", []() {
    if (!passOk()) return;
    String u = web.arg("u");
    if (u.length() && !u.endsWith("/")) u += "/";
    prefs.putString("upd", u);
    web.send(200, "text/plain", "OK: " + u);
  });
  web.on("/rollback", []() {
    if (!passOk()) return;
    bool ok = rollbackFirmware();
    web.send(200, "text/plain", ok ? "OK, повертаю попередню версію..." : "Немає попередньої версії");
    if (ok) { delay(500); ESP.restart(); }
  });
  web.on("/reboot", []() {
    web.send(200, "text/plain", "ok");
    delay(300);
    ESP.restart();
  });
  web.on("/sdmount", []() {
    sdOk = sdMount(false);
    web.send(200, "text/plain", sdOk ? "OK: карта змонтована" : "Не вдалося: " + sdCardInfo());
  });
  web.on("/sdformat", []() {
    if (!passOk()) return;
    showScreen("microSD", "форматую карту...", C_WARN);
    sdOk = sdMount(true);
    dirty = true;
    web.send(200, "text/plain", sdOk ? "OK: карта відформатована і змонтована" : "Не вдалося: " + sdCardInfo());
  });
  web.on("/update", HTTP_POST,
    []() {
      bool ok = webOtaOk && !Update.hasError();
      web.send(200, "text/plain", ok ? "OK, перезапуск..." : (webOtaOk ? "Помилка оновлення" : "Невірний пароль"));
      if (ok) { delay(500); ESP.restart(); }
      dirty = true;
    },
    []() {
      HTTPUpload &up = web.upload();
      if (up.status == UPLOAD_FILE_START) {
        webOtaOk = (web.arg("p") == OTA_PASS);
        if (!webOtaOk) return;
        showScreen("Оновлення", "по Wi-Fi, не вимикай", C_ACCENT);
        if (!Update.begin(UPDATE_SIZE_UNKNOWN)) webOtaOk = false;
      } else if (up.status == UPLOAD_FILE_WRITE && webOtaOk) {
        if (Update.write(up.buf, up.currentSize) != up.currentSize) webOtaOk = false;
      } else if (up.status == UPLOAD_FILE_END && webOtaOk) {
        if (!Update.end(true)) webOtaOk = false;
      }
    });
}

void otaSetup() {
  ArduinoOTA.setHostname(devId.c_str());
  ArduinoOTA.setPassword(OTA_PASS);
  ArduinoOTA.onStart([]() { showScreen("Оновлення", "по Wi-Fi, не вимикай", C_ACCENT); });
  ArduinoOTA.onProgress([](unsigned int done, unsigned int total) { updProgress(done, total, "записую"); });
  ArduinoOTA.onEnd([]() { showScreen("Готово", "перезапуск...", C_GOOD); });
  ArduinoOTA.onError([](ota_error_t e) { showScreen("Помилка", "оновлення не вдалося", C_WARN); dirty = true; });
  ArduinoOTA.begin();
  otaStarted = true;
}

// keep the UI upright however the puck is turned (tracked from the accelerometer)
void orientTick(uint32_t now) {
  static uint32_t last = 0;
  static float drawnAng = 0;
  static bool turning = false;
  if (!screenOn || now - last < 40) return;
  last = now;
  bool lock = top()->lockOrient() || !cfg.autorot || (!ownDrv && !rotBuf) || !imuOk;
  float target;
  if (lock) {
    target = 0;
  } else {
    float ax, ay;
    if (!imuAccel(ax, ay)) return;
    float gx = ax * uRx + ay * uRy, gy = ax * uDx + ay * uDy;
    if (hypotf(gx, gy) < 0.35f) return;  // lying flat: keep the last angle
    target = atan2f(-gx, gy);
  }
  float d = target - dispAng;
  while (d > PI) d -= 2 * PI;
  while (d < -PI) d += 2 * PI;
  if (lock) {
    dispAng = target;
  } else {
    if (!turning && fabsf(d) > 0.06f) turning = true;  // ~3.5 deg dead band against jitter
    if (turning) {
      dispAng += d * 0.35f;
      if (fabsf(d) < 0.01f) turning = false;
    }
  }
  float a = dispAng;
  while (a > PI) a -= 2 * PI;
  while (a < -PI) a += 2 * PI;
  dispAng = a;
  float moved = fabsf(a - drawnAng);
  if (moved > PI) moved = 2 * PI - moved;
  if (moved > 0.008f) {
    drawnAng = a;
    dirty = true;
  }
}

// ======================================================================
// Background services
// ======================================================================
void services(uint32_t now) {
  web.handleClient();
  if (otaStarted) ArduinoOTA.handle();
  if (portalActive) {
    if (wm.process() || now - portalStart > 610000) {
      portalActive = false;
      web.begin();
      dirty = true;
    }
  }
  if (!otaStarted && WiFi.status() == WL_CONNECTED) otaSetup();
  if (rtcSyncPending) {
    rtcSyncPending = false;
    rtcWrite(time(nullptr));
  }
  if (tmr.running && (int32_t)(now - tmr.endAt) >= 0) {
    tmr.running = false;
    tmr.remain = 0;
    tmr.done = true;
    wakeScreen();
    if (top() != appScr[4]) navPush(appScr[4], TR_ZOOM_IN, CX, CY);
    dirty = true;
  }
  static uint32_t nextUpd = 60000;
  if (updNow || now > nextUpd) {
    bool idle = !screenOn || depth == 1 || top() == scrHub || updNow;
    if (WiFi.status() != WL_CONNECTED) {
      if (updNow) updMsg = "немає Wi-Fi";
      updNow = false;
      nextUpd = now + 60000;
    } else if (!idle || tr.active) {
      nextUpd = now + 60000;
    } else {
      nextUpd = now + 600000;
      bool f = updForce;
      updNow = updForce = false;
      checkAndUpdate(f);
    }
  }
  static uint32_t lastSec = 0;
  if (now - lastSec >= 1000) {
    lastSec = now;
    fps = frames;
    frames = 0;
  }
}

// ======================================================================
// Setup / loop
// ======================================================================
void setup() {
  Serial.begin(115200);
  delay(400);
  Serial.printf("\n[boot] EspHub %s, reset reason %d\n", FW_VERSION, (int)esp_reset_reason());
  bootGuardBegin();
  DBG("guard ok");
  i2cMux = xSemaphoreCreateMutex();
  Network.begin();  // TCP/IP stack up even if Wi-Fi later fails
  Wire.begin(I2C_SDA, I2C_SCL, 400000);
  Wire.setTimeOut(50);
  pinMode(BOOT_BTN, INPUT_PULLUP);

  Preferences sp;
  sp.begin("esphub", true);
  uint32_t spiHz = (uint32_t)sp.getUChar("spi", 40) * 1000000UL;
  sp.end();
  DBG("gfx begin");
  if (!gfx->begin(spiHz)) {
    Serial.println("Display init failed");
    while (true) delay(1000);
  }
  Preferences dp;
  dp.begin("esphub", true);
  bool wantOwn = dp.getUChar("drv", 0) == 1;
  dp.end();
  if (wantOwn) ownDrv = lcdInitOwn(spiHz);
  gfx->setUTF8Print(true);
  fb = bg = shown = bufA = gfx->getFramebuffer();
  bufB = (uint16_t *)ps_malloc(NPIX * 2);
  rotBuf = (uint16_t *)ps_malloc(NPIX * 2);
  panelMux = xSemaphoreCreateMutex();
  beBuf = (uint16_t *)heap_caps_malloc(W * 16 * 2, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
  xTaskCreatePinnedToCore(flushTask, "flush", 4096, nullptr, 2, &flushTaskH, 0);
  setBright(0);

  wall = (uint16_t *)ps_malloc(NPIX * 2);
  wallBlur = (uint16_t *)ps_malloc(NPIX * 2);
  dimBg = (uint16_t *)ps_malloc(NPIX * 2);
  snap = (uint16_t *)ps_malloc(NPIX * 2);
  nbuf = (uint16_t *)ps_malloc(NPIX * 2);
  iconSpr = (uint16_t *)ps_malloc(NAPPS * ICON_D * ICON_D * 2);
  iconA = (uint8_t *)ps_malloc(ICON_D * ICON_D);
  wallMask = (uint8_t *)ps_malloc(NPIX);
  if (!bufB || !wall || !wallBlur || !dimBg || !snap || !nbuf || !iconSpr || !iconA || !wallMask) {
    setBright(150);
    showScreen("Помилка", "немає PSRAM: перевір PSRAM OPI", C_WARN);
    while (true) delay(1000);
  }

  DBG("psram ok");
  prefs.begin("esphub", false);
  loadCfg();
  flushBE = prefs.getBool("flushbe", false);
  setenv("TZ", TZ_STR, 1);
  tzset();

  gfx->fillScreen(0);
  textC("EspHub", CY + 10, F_TITLE, C_TEXT);
  present();
  for (int b = 0; b <= cfg.bright; b += 8) { setBright(b); delay(4); }
  curBright = cfg.bright;

  DBG("splash shown");
  pmuInit();
  pmuRead();
  DBG("pmu ok");
  imuInit();
  touchInit();
  {
    String sc = "i2c:";
    for (uint8_t a = 1; a < 127; a++)
      if (i2cProbe(a)) sc += " " + String(a, HEX);
    DBG(sc.c_str());
  }
  loadTilt();
  DBG("touch ok");
  rtcBoot();

  uint64_t chip = ESP.getEfuseMac();
  char idbuf[16];
  snprintf(idbuf, sizeof(idbuf), "esp-%02x%02x%02x", (uint8_t)(chip >> 24), (uint8_t)(chip >> 32), (uint8_t)(chip >> 40));
  devId = idbuf;
  devName = prefs.getString("name", devId);
  apName = "EspHub-" + devId.substring(4);

  DBG("rtc ok");
  sdOk = sdMount(false);

  DBG("sd done");
  makeWallpaper(cfg.wallId == 3 ? 3 : cfg.wallId);
  DBG("wallpaper ok");
  buildIcons();
  ringR[0] = 0;
  ringR[1] = 36;
  for (int r = 2; r <= RINGS; r++) ringR[r] = ringR[1] + (r - 1) * (218 - ringR[1]) / (RINGS - 1);
  makeBallSprite();

  DBG("icons ok");
  scrFace = new FaceScreen();
  scrHub = new HubScreen();
  scrQuick = new QuickScreen();
  scrMsgView = new MsgViewScreen();
  scrPicker = new PickerScreen();
  scrWifi = new WifiScreen();
  scrAbout = new AboutScreen();
  appScr[0] = new SettingsScreen();
  appScr[1] = new MazeScreen();
  appScr[2] = new LevelScreen();
  appScr[3] = new StopwatchScreen();
  appScr[4] = new TimerScreen();
  appScr[5] = new LightScreen();
  appScr[6] = new MsgsScreen();
  appScr[7] = scrAbout;

  DBG("screens ok");
  webSetup();
  bool resetWifi = digitalRead(BOOT_BTN) == LOW;
  if (cfg.wifi || resetWifi) {
    wifiOn();
    if (resetWifi) {
      wm.resetSettings();
      while (digitalRead(BOOT_BTN) == LOW) delay(10);
    }
  }
  if (!wifiBroken && ((cfg.wifi && !wifiSaved()) || resetWifi)) startPortal();
  else if (!wifiBroken) web.begin();

  DBG("wifi started");
  stackS[0] = scrFace;
  stackT[0] = TR_NONE;
  depth = 1;
  scrFace->enter();
  if (portalActive) navPush(scrWifi, TR_NONE, CX, CY);
  lastInput = millis();
  dirty = true;
  xTaskCreatePinnedToCore(touchTask, "touch", 3072, nullptr, 3, nullptr, 0);
  DBG("setup done");
}

void loop() {
  uint32_t now = millis();
  static uint32_t lastAlive = 0;
  if (now - lastAlive > 5000) {
    lastAlive = now;
    Serial.printf("[alive] up %lus heap %u psram %u screen %d wifi %d ip %s bat %d%% %dmV\n", (unsigned long)(now / 1000),
                  (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getFreePsram(), (int)screenOn, (int)WiFi.status(),
                  WiFi.localIP().toString().c_str(), bat.pct, bat.mv);
  }
  bootGuardTick();
  services(now);
  inputTick(now);
  orientTick(now);
  powerTick(now);
  if (!screenOn) {
    static int lastMin = -1;
    if (cfg.aod) {
      struct tm t;
      getNow(t);
      if (t.tm_min != lastMin) { lastMin = t.tm_min; aodDraw(); }
    }
    delay(20);
    return;
  }
  if (tr.active) {
    transStep(now);
    return;
  }
  Screen *s = top();
  if (s->tick(now)) dirty = true;
  if (dirty) {
    dirty = false;
    uint32_t t0 = micros();
    s->draw();
    drawUs = micros() - t0;
    if (s->animated()) presentAsync();
    else {
      waitFlush();
      present();
    }
  } else {
    delay(3);
  }
}
