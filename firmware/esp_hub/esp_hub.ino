// EspHub OS 3 — black OLED interface for Waveshare ESP32-S3-Touch-AMOLED-1.75(-G)
//
// Design: true-black background, one accent colour, white text, nothing lit that does not carry information.
// Rendering: the frame is redrawn in RAM, but only the changed rectangle is sent to the display
// (most screens change a few percent of the pixels), by a second core while the first keeps drawing.
// Wi-Fi, web page, updates and battery reading run on their own task, so they never stall the UI.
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
#define FW_VERSION "3.0.1"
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
#define STAGE_PX 8192

#define RGB565(r, g, b) ((uint16_t)(((((int)(r)) & 0xF8) << 8) | ((((int)(g)) & 0xFC) << 3) | (((int)(b)) >> 3)))
#define C_TEXT 0xFFFF
#define C_DIM RGB565(138, 138, 138)
#define C_FAINT RGB565(48, 48, 48)
#define C_WARN RGB565(255, 70, 60)
#define C_GOOD RGB565(60, 230, 110)
#define C_ACCENT (ACCENTS[cfg.accent % NACC])
#define C_FLOOR 0x0000
#define C_WALL RGB565(190, 190, 190)
#define C_GOAL RGB565(0, 200, 120)
#define C_GOAL2 RGB565(0, 110, 70)

#define F_SMALL u8g2_font_9x15_t_cyrillic
#define F_BODY u8g2_font_10x20_t_cyrillic
#define F_TITLE u8g2_font_inr24_t_cyrillic
#define F_TIME u8g2_font_logisoso92_tn
#define F_AOD u8g2_font_logisoso62_tn
#define F_NUM u8g2_font_logisoso50_tn
#define F_NUM2 u8g2_font_logisoso28_tn

#define NAPPS 8
#define NACC 6

// ======================================================================
// Types (kept above the first function: Arduino puts its prototypes there)
// ======================================================================
struct Cell { int8_t r, j; };
struct AppDef { const char *key; const char *name; };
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
  uint8_t accent = 0;
  bool tswap = false, tfx = false, tfy = false;
  bool autorot = true;
};
enum TransType { TR_NONE, TR_SLIDE_L, TR_SLIDE_R, TR_SLIDE_D, TR_SLIDE_U, TR_ZOOM_IN };
enum NavOp { NAV_NONE, NAV_PUSH, NAV_POP, NAV_HOME };
enum CmdType { CMD_PWR, CMD_BACK, CMD_WAKE, CMD_APP, CMD_TEXT, CMD_REFRESH };
struct Sim { bool active = false; uint32_t t0 = 0, dur = 0, hold = 0; int x0 = 0, y0 = 0, x1 = 0, y1 = 0; };
struct Gest {
  bool down = false, moved = false, longDone = false, edge = false, ignore = false;
  int x0 = 0, y0 = 0, x = 0, y = 0, lx = 0, ly = 0;
  uint32_t t0 = 0, lt = 0;
  float vx = 0, vy = 0;
};
struct TSample { bool p; int16_t x, y; uint32_t t; };
struct TimerState { int setMin = 5; bool running = false, done = false; uint32_t endAt = 0, remain = 0; };
struct Rect { int16_t x0, y0, x1, y1; };  // x1, y1 exclusive
struct UiCmd { uint8_t type; char s[200]; };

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

class Screen {
 public:
  virtual ~Screen() {}
  virtual const char *name() { return "?"; }
  virtual void enter() {}
  virtual void resume() {}
  virtual void leave() {}
  virtual void draw() {}
  virtual bool tick(uint32_t now) { return false; }  // true: redraw everything
  virtual void onDown(int x, int y) {}
  virtual void onDrag(int x, int y, int dx, int dy) {}
  virtual void onUp(int x, int y, int dx, int dy, float vx, float vy, bool tap);
  virtual void onLong(int x, int y) {}
  virtual bool backByEdge() { return true; }
  virtual bool direct() { return false; }  // draws to the panel itself (maze)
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
Arduino_Canvas *gfx = new Arduino_Canvas(W, H, panel);

uint16_t *fb, *bg, *front, *stage;
uint8_t *wallMask;
SemaphoreHandle_t panelMux, i2cMux = nullptr;
TaskHandle_t flushTaskH;
QueueHandle_t uiQ;
volatile bool flushBusy = false;
Rect flushRect;
float flushAng = 0;
volatile int wantBright = 0, hwBright = -1, wantPower = 1, hwPower = 1;
volatile float dispAng = 0;
Rect dirtyR = {0, 0, 0, 0};
bool dirtyAny = false;

Preferences prefs;
WebServer web(80);
WiFiManager wm;
Settings cfg;
Battery bat;
TimerState tmr;
String devId, devName, apName;
volatile bool sdOk = false, screenOn = true, tpOk = false, rtcOk = false;
volatile bool wifiBroken = false, portalActive = false, otaStarted = false, sntpStarted = false, rtcSyncPending = false;
volatile bool wifiApplyReq = false, portalReq = false, portalStopReq = false, batReq = true;
uint32_t lastInput = 0, portalStart = 0;
float curBrightF = 0, fadeK = 1;
uint8_t fadePhase = 0, pendOp = NAV_NONE, pendT = TR_NONE;
Screen *pendS = nullptr;
uint32_t fadeT0 = 0;

Screen *stackS[8];
uint8_t stackT[8];
int depth = 0;
Sim sim;
Gest gs;
Msg msgs[10];
int msgCount = 0, unread = 0;
uint32_t frames = 0, fps = 0, flushUs = 0, drawUs = 0, worstUs = 0, worstShown = 0;
String updMsg = "ще не перевіряли", updVer;
volatile bool updNow = false, updForce = false, webOtaOk = false;
volatile int updState = 0, updPct = 0;  // 0 idle, 1 downloading, 2 writing, 3 done

const uint16_t ACCENTS[NACC] = {RGB565(0, 229, 255), RGB565(255, 128, 32), RGB565(160, 255, 64),
                                RGB565(255, 72, 150), RGB565(170, 120, 255), RGB565(255, 255, 255)};
const char *ACC_NAMES[NACC] = {"бірюзовий", "помаранчевий", "лайм", "рожевий", "фіолетовий", "білий"};
const AppDef APPS[NAPPS] = {
  {"settings", "Налаштування"}, {"maze", "Лабіринт"}, {"level", "Рівень"}, {"stopwatch", "Секундомір"},
  {"timer", "Таймер"}, {"light", "Ліхтарик"}, {"messages", "Повідомлення"}, {"about", "Про пристрій"},
};
const char *DAYS[7] = {"Нд", "Пн", "Вт", "Ср", "Чт", "Пт", "Сб"};
const char *MONTHS[12] = {"січ", "лют", "бер", "кві", "тра", "чер", "лип", "сер", "вер", "жов", "лис", "гру"};

Screen *appScr[NAPPS];
Screen *scrFace, *scrApps, *scrQuick, *scrMsgView, *scrPicker, *scrWifi, *scrAbout;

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

void fillRectC(int x0, int y0, int x1, int y1, uint16_t c) {
  x0 = Px::imax(0, x0); y0 = Px::imax(0, y0); x1 = Px::imin(W, x1); y1 = Px::imin(H, y1);
  for (int y = y0; y < y1; y++) {
    uint16_t *r = fb + y * W;
    if (c == 0) memset(r + x0, 0, (x1 - x0) * 2);
    else
      for (int x = x0; x < x1; x++) r[x] = c;
  }
}
void clearFb() { memset(fb, 0, NPIX * 2); }

// ======================================================================
// Frame pipeline: draw the whole frame in RAM, send only the changed rectangle
// ======================================================================
void inval(int x0, int y0, int x1, int y1) {
  x0 = Px::imax(0, x0); y0 = Px::imax(0, y0); x1 = Px::imin(W, x1); y1 = Px::imin(H, y1);
  if (x1 <= x0 || y1 <= y0) return;
  if (!dirtyAny) {
    dirtyR = {(int16_t)x0, (int16_t)y0, (int16_t)x1, (int16_t)y1};
    dirtyAny = true;
    return;
  }
  dirtyR.x0 = Px::imin(dirtyR.x0, x0);
  dirtyR.y0 = Px::imin(dirtyR.y0, y0);
  dirtyR.x1 = Px::imax(dirtyR.x1, x1);
  dirtyR.y1 = Px::imax(dirtyR.y1, y1);
}
void invalAll() { inval(0, 0, W, H); }
void invalCircle(float x, float y, float r) { inval((int)(x - r - 2), (int)(y - r - 2), (int)(x + r + 3), (int)(y + r + 3)); }

void panelLock() { xSemaphoreTake(panelMux, portMAX_DELAY); }
void panelUnlock() { xSemaphoreGive(panelMux); }
// brightness and display power are applied by the flush task, between transfers (no bus contention)
void applyPanelReqs() {
  int p = wantPower, b = wantBright;
  if (p != hwPower) {
    if (p) panel->displayOn();
    else panel->displayOff();
    hwPower = p;
  }
  if (b != hwBright) {
    panel->setBrightness((uint8_t)b);
    hwBright = b;
  }
}

// send a rectangle of `front` to the glass, turned by `a` radians around the centre
void sendRect(Rect r, float a) {
  if (fabsf(a) < 0.002f) {
    int x0 = r.x0 & ~1, x1 = Px::imin(W, (r.x1 + 1) & ~1), y0 = r.y0 & ~1, y1 = Px::imin(H, (r.y1 + 1) & ~1);
    int w = x1 - x0;
    if (w <= 0 || y1 <= y0) return;
    int rows = Px::imax(2, (STAGE_PX / w) & ~1);  // the controller needs even row starts and heights
    for (int y = y0; y < y1; y += rows) {
      int n = Px::imin(rows, y1 - y);
      for (int i = 0; i < n; i++) memcpy(stage + i * w, front + (y + i) * W + x0, w * 2);
      panel->draw16bitRGBBitmap(x0, y, stage, w, n);
    }
    return;
  }
  float c = cosf(a), s = sinf(a);
  float xs[4] = {(float)r.x0, (float)r.x1, (float)r.x0, (float)r.x1}, ys[4] = {(float)r.y0, (float)r.y0, (float)r.y1, (float)r.y1};
  float mnx = 1e9f, mny = 1e9f, mxx = -1e9f, mxy = -1e9f;
  for (int k = 0; k < 4; k++) {
    float dx = xs[k] - CX, dy = ys[k] - CY;
    float px = CX + c * dx - s * dy, py = CY + s * dx + c * dy;
    mnx = fminf(mnx, px); mxx = fmaxf(mxx, px);
    mny = fminf(mny, py); mxy = fmaxf(mxy, py);
  }
  int x0 = Px::imax(0, (int)floorf(mnx) - 2) & ~1, x1 = Px::imin(W, ((int)ceilf(mxx) + 3) & ~1);
  int y0 = Px::imax(0, (int)floorf(mny) - 2) & ~1, y1 = Px::imin(H, ((int)ceilf(mxy) + 3) & ~1);
  int w = x1 - x0;
  if (w <= 0 || y1 <= y0) return;
  int rows = Px::imax(2, (STAGE_PX / w) & ~1);  // the controller needs even row starts and heights
  int32_t stx = (int32_t)(c * 65536.0f), sty = (int32_t)(-s * 65536.0f);
  for (int y = y0; y < y1; y += rows) {
    int n = Px::imin(rows, y1 - y);
    for (int i = 0; i < n; i++) {
      int py = y + i;
      uint16_t *o = stage + i * w;
      float dy = py + 0.5f - CY, hw2 = 233.0f * 233.0f - dy * dy;
      int xa = x1, xb = x1;
      if (hw2 > 0) {
        float hw = sqrtf(hw2);
        xa = Px::imax(x0, (int)(CX - hw));
        xb = Px::imin(x1, (int)(CX + hw) + 1);
        if (xb < xa) xb = xa;
      } else {
        xa = xb = x0;
      }
      if (xa > x0) memset(o, 0, (xa - x0) * 2);
      if (xb < x1) memset(o + (xb - x0), 0, (x1 - xb) * 2);
      float dx0 = xa + 0.5f - CX;
      int32_t qx = (int32_t)((CX + c * dx0 + s * dy) * 65536.0f), qy = (int32_t)((CY - s * dx0 + c * dy) * 65536.0f);
      for (int px = xa; px < xb; px++) {
        int ix = qx >> 16, iy = qy >> 16;
        o[px - x0] = ((unsigned)ix < (unsigned)W && (unsigned)iy < (unsigned)H) ? front[iy * W + ix] : 0;
        qx += stx;
        qy += sty;
      }
    }
    panel->draw16bitRGBBitmap(x0, y, stage, w, n);
  }
}

void flushTask(void *arg) {
  for (;;) {
    uint32_t n = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(6));
    panelLock();
    applyPanelReqs();
    if (n && flushBusy) {
      uint32_t t = micros();
      sendRect(flushRect, flushAng);
      flushUs = micros() - t;
    }
    panelUnlock();
    if (n) flushBusy = false;
  }
}
void waitFlush() {
  while (flushBusy) vTaskDelay(1);
}
void copyToFront(Rect r) {
  int w = r.x1 - r.x0;
  if (w == W) memcpy(front + r.y0 * W, fb + r.y0 * W, (size_t)(r.y1 - r.y0) * W * 2);
  else
    for (int y = r.y0; y < r.y1; y++) memcpy(front + y * W + r.x0, fb + y * W + r.x0, w * 2);
}
// asynchronous: copy the changed rectangle and let the second core send it
void presentRect(Rect r) {
  waitFlush();
  float a = dispAng;
  copyToFront(r);
  flushRect = r;
  flushAng = a;
  flushBusy = true;
  xTaskNotifyGive(flushTaskH);
  frames++;
}
// synchronous full frame (splash, maze, AOD, update screens)
void present() {
  waitFlush();
  memcpy(front, fb, NPIX * 2);
  panelLock();
  applyPanelReqs();
  sendRect({0, 0, W, H}, dispAng);
  panelUnlock();
  frames++;
}
void panelBlit(int x, int y, uint16_t *p, int w, int h) {
  panelLock();
  panel->draw16bitRGBBitmap(x, y, p, w, h);
  panelUnlock();
}

void showScreen(const String &title, const String &body, uint16_t col) {
  clearFb();
  textC(title.c_str(), CY - 30, F_TITLE, col);
  String lines[6];
  int n = wrapText(body, lines, 6, 22);
  for (int i = 0; i < n; i++) textC(lines[i].c_str(), CY + 12 + i * 24, F_BODY, C_DIM);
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
  cfg.accent = prefs.getUChar("accent", 0) % NACC;
  cfg.tswap = prefs.getBool("tswap", false);
  cfg.tfx = prefs.getBool("tfx", false);
  cfg.tfy = prefs.getBool("tfy", false);
  cfg.autorot = prefs.getBool("autorot", true);
}
void saveCfg() {
  prefs.putUChar("bright", cfg.bright);
  prefs.putUShort("tmo", cfg.timeout);
  prefs.putBool("aod", cfg.aod);
  prefs.putUChar("face", cfg.face);
  prefs.putBool("wifi", cfg.wifi);
  prefs.putBool("saver", cfg.saver);
  prefs.putBool("anim", cfg.anim);
  prefs.putUChar("accent", cfg.accent);
  prefs.putBool("tswap", cfg.tswap);
  prefs.putBool("tfx", cfg.tfx);
  prefs.putBool("tfy", cfg.tfy);
  prefs.putBool("autorot", cfg.autorot);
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
  clearFb();
  struct tm t;
  bool ok = getNow(t);
  int off = ok ? ((t.tm_min % 5) - 2) * 5 : 0;
  char buf[24];
  if (ok) strftime(buf, sizeof(buf), "%H:%M", &t);
  else strcpy(buf, "--:--");
  textAt(buf, CX + off, CY + 31 + off, F_AOD, RGB565(150, 150, 150), 1);
  if (ok) {
    snprintf(buf, sizeof(buf), "%s, %d %s", DAYS[t.tm_wday], t.tm_mday, MONTHS[t.tm_mon]);
    textAt(buf, CX + off, CY - 52 + off, F_BODY, RGB565(90, 90, 90), 1);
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
  fadePhase = 0;
  fadeK = 1;
  gs.down = false;
  screenOn = false;
  dispAng = 0;
  if (cfg.aod) {
    aodDraw();
    wantBright = 30;
  } else {
    clearFb();
    present();
    wantBright = 0;
    wantPower = 0;
  }
  curBrightF = wantBright;
  setCpuFrequencyMhz(80);
  wifiApplyReq = true;
}
void wakeScreen() {
  lastInput = millis();
  if (screenOn) return;
  setCpuFrequencyMhz(240);
  wantPower = 1;
  curBrightF = 0;
  wantBright = 0;
  screenOn = true;
  stackS[0]->resume();
  invalAll();
  batReq = true;
  wifiApplyReq = true;
}

void powerTick(uint32_t now) {
  if (!screenOn) return;
  Screen *s = top();
  int tgt = s->brightOverride() >= 0 ? s->brightOverride() : cfg.bright;
  bool lock = s->keepAwake() || tmr.done || gs.down || portalActive || updState;
  int32_t idle = (int32_t)(millis() - lastInput), to = (int32_t)cfg.timeout * 1000;
  if (idle < 0) idle = 0;
  if (!lock && idle > to) {
    sleepScreen();
    return;
  }
  if (!lock && idle + 4000 > to) tgt = Px::imax(4, tgt / 5);
  float out = tgt * fadeK * fadeK;
  if (fadePhase) curBrightF = out;
  else {
    curBrightF += (out - curBrightF) * 0.22f;
    if (fabsf(out - curBrightF) < 1.5f) curBrightF = out;
  }
  wantBright = (int)(curBrightF + 0.5f);
}

// ======================================================================
// Navigation: a short dip of the panel brightness hides the switch (costs no drawing at all)
// ======================================================================
void doNav(uint8_t op, Screen *s, uint8_t t) {
  if (op == NAV_PUSH) {
    if (depth >= 8) return;
    stackS[depth] = s;
    stackT[depth] = t;
    depth++;
    s->enter();
  } else if (op == NAV_POP) {
    if (depth <= 1) return;
    top()->leave();
    depth--;
    top()->resume();
  } else if (op == NAV_HOME) {
    while (depth > 1) {
      top()->leave();
      depth--;
    }
    top()->resume();
  }
  invalAll();
}
void requestNav(uint8_t op, Screen *s, uint8_t t) {
  if (op == NAV_PUSH && depth >= 8) return;
  if ((op == NAV_POP || op == NAV_HOME) && depth <= 1) return;
  bool direct = top()->direct() || (op == NAV_PUSH && s && s->direct());
  if (!cfg.anim || !screenOn || fadePhase || direct) {
    doNav(op, s, t);
    return;
  }
  pendOp = op;
  pendS = s;
  pendT = t;
  fadePhase = 1;
  fadeT0 = millis();
}
void navPush(Screen *s, uint8_t type) { requestNav(NAV_PUSH, s, type); }
void navPop() { requestNav(NAV_POP, nullptr, TR_NONE); }
void navHome() { requestNav(NAV_HOME, nullptr, TR_NONE); }

void fadeTick(uint32_t now) {
  if (fadePhase == 1) {
    float e = (int32_t)(now - fadeT0) / 70.0f;
    fadeK = 1 - Px::clampf(e, 0, 1);
    if (e >= 1) {
      fadeK = 0;
      doNav(pendOp, pendS, pendT);
      pendOp = NAV_NONE;
      fadePhase = 2;
      fadeT0 = 0;
    }
  } else if (fadePhase == 2) {
    if (!fadeT0) {
      if (!dirtyAny && !flushBusy) fadeT0 = now;  // new screen fully on the glass: fade in
    } else {
      float e = (int32_t)(now - fadeT0) / 150.0f;
      fadeK = Px::clampf(e, 0, 1);
      if (e >= 1) {
        fadeK = 1;
        fadePhase = 0;
      }
    }
  }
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

// ======================================================================
// Input
// ======================================================================
void onPwr() {
  if (!screenOn) { wakeScreen(); return; }
  lastInput = millis();
  if (tmr.done) { tmr.done = false; invalAll(); return; }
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
    gs.ignore = (!screenOn && !sim.active) || fadePhase != 0;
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

void addMessage(const String &text, const String &from);
void openByKey(const String &k);
void postCmd(uint8_t type, const String &s) {
  UiCmd c;
  c.type = type;
  strncpy(c.s, s.c_str(), sizeof(c.s) - 1);
  c.s[sizeof(c.s) - 1] = 0;
  xQueueSend(uiQ, &c, 0);
}
void uiCmds() {
  UiCmd c;
  while (xQueueReceive(uiQ, &c, 0) == pdTRUE) {
    switch (c.type) {
      case CMD_PWR: onPwr(); break;
      case CMD_BACK: onBack(); break;
      case CMD_WAKE: wakeScreen(); break;
      case CMD_APP: openByKey(c.s); break;
      case CMD_TEXT: addMessage(c.s, "веб"); break;
      case CMD_REFRESH:
        wakeScreen();
        stackS[0]->resume();
        invalAll();
        break;
    }
  }
}

// ======================================================================
// Tilt maze (QMI8658 accelerometer)
// ======================================================================
#define RINGS 7
const int ringCount[RINGS] = {1, 6, 12, 12, 24, 24, 24};
float ringR[RINGS + 1];
uint8_t openIn[RINGS][24], openCW[RINGS][24], visited[RINGS][24];
bool mazeAbort = false;

void bgService() { vTaskDelay(1); }  // the web page runs on its own task now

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
uint16_t fadeTo(uint16_t c, float k) { return Px::mix(c, 0, (int)(Px::clampf(k, 0, 1) * 32 + 0.5f)); }
String onOff(bool v) { return v ? "увімкнено" : "вимкнено"; }
void setBrightPct(int v) { cfg.bright = Px::imax(10, v * 255 / 100); }
void drawBolt(float x, float y, float s, uint16_t c) {
  lineAA(x + 2.5f * s, y - 7 * s, x - 2.5f * s, y + 0.5f * s, 2.2f * s, c, 32);
  lineAA(x - 2.5f * s, y + 0.5f * s, x + 2.5f * s, y - 0.5f * s, 2.2f * s, c, 32);
  lineAA(x + 2.5f * s, y - 0.5f * s, x - 2.5f * s, y + 7 * s, 2.2f * s, c, 32);
}
// invalidate the pixels an arc can touch between two angles (clock degrees)
void invalArc(float r, float th, float a0, float a1) {
  if (a1 < a0) { invalAll(); return; }
  for (float a = a0;; a += 8) {
    if (a > a1) a = a1;
    float rr = a * DEG_TO_RAD;
    invalCircle(CX + sinf(rr) * r, CY - cosf(rr) * r, th);
    if (a >= a1) break;
  }
}

// ---------------- watch face ----------------
void handPts(float deg, float len, float tail, float &x0, float &y0, float &x1, float &y1) {
  float a = deg * DEG_TO_RAD, sa = sinf(a), ca = cosf(a);
  x0 = CX - sa * tail; y0 = CY + ca * tail;
  x1 = CX + sa * len; y1 = CY - ca * len;
}
void invalHand(float deg, float len, float tail, float w) {
  float x0, y0, x1, y1;
  handPts(deg, len, tail, x0, y0, x1, y1);
  inval((int)(fminf(x0, x1) - w - 2), (int)(fminf(y0, y1) - w - 2), (int)(fmaxf(x0, x1) + w + 3), (int)(fmaxf(y0, y1) + w + 3));
}
void drawHand(float deg, float len, float tail, float w, uint16_t col) {
  float x0, y0, x1, y1;
  handPts(deg, len, tail, x0, y0, x1, y1);
  lineAA(x0, y0, x1, y1, w, col, 32);
}

class FaceScreen : public Screen {
 public:
  int lastSec = -1, lastMin = -1, lastDay = -1, lastPct = -9, lastUnread = -1, shownSec = 0;
  bool lastChg = false, lastOk = false;
  float dotA = 0, dotFrom = 0, dotTo = 0;
  uint32_t dotT0 = 0;
  bool dotAnim = false;
  const char *name() { return "face"; }
  bool backByEdge() { return false; }
  void enter() { lastMin = -1; }
  void resume() { lastMin = -1; }
  static void dotPos(float a, float &x, float &y) {
    float r = a * DEG_TO_RAD;
    x = CX + sinf(r) * 216;
    y = CY - cosf(r) * 216;
  }
  bool tick(uint32_t now) {
    struct tm t;
    bool ok = getNow(t);
    if (lastMin < 0 || ok != lastOk) {
      lastOk = ok; lastMin = t.tm_min; lastDay = t.tm_mday; lastSec = t.tm_sec; shownSec = t.tm_sec;
      lastPct = bat.pct; lastChg = bat.charging; lastUnread = unread;
      dotA = dotTo = t.tm_sec * 6.0f;
      dotAnim = false;
      return true;
    }
    bool analog = cfg.face == 1;
    if (t.tm_min != lastMin) {
      lastMin = t.tm_min;
      if (analog) invalAll();
      else inval(CX - 175, CY - 54, CX + 175, CY + 54);
    }
    if (t.tm_mday != lastDay) { lastDay = t.tm_mday; invalAll(); }
    if (bat.pct != lastPct || bat.charging != lastChg) {
      lastPct = bat.pct; lastChg = bat.charging;
      if (analog) inval(CX - 70, CY - 104, CX + 70, CY - 70);
      else inval(CX - 90, CY + 70, CX + 90, CY + 102);
    }
    if (unread != lastUnread) { lastUnread = unread; invalCircle(CX, CY + 124, 6); }
    if (t.tm_sec != lastSec) {
      lastSec = t.tm_sec;
      if (analog) {
        invalHand(shownSec * 6.0f, 198, 36, 3);
        shownSec = t.tm_sec;
        invalHand(shownSec * 6.0f, 198, 36, 3);
        invalCircle(CX, CY, 10);
      } else {
        dotFrom = dotA;
        dotTo = t.tm_sec * 6.0f;
        if (dotTo < dotFrom - 180) dotTo += 360;
        dotT0 = now;
        dotAnim = cfg.anim;
        if (!cfg.anim) moveDot(dotTo);
      }
    }
    if (dotAnim) {
      float e = (int32_t)(now - dotT0) / 260.0f;
      if (e >= 1) { e = 1; dotAnim = false; }
      moveDot(dotFrom + (dotTo - dotFrom) * Px::ease(e));
    }
    return false;
  }
  void moveDot(float a) {
    float x, y;
    dotPos(dotA, x, y);
    invalCircle(x, y, 7);
    dotA = a >= 360 ? a - 360 : a;
    dotPos(dotA, x, y);
    invalCircle(x, y, 7);
  }
  void drawDigital(struct tm &t, bool ok) {
    char buf[40];
    for (int i = 0; i < 12; i++) {
      float a = i * 30 * DEG_TO_RAD;
      fillCircleAA(CX + sinf(a) * 216, CY - cosf(a) * 216, i % 3 ? 1.5f : 2.4f, i % 3 ? C_FAINT : RGB565(90, 90, 90), 32);
    }
    if (ok) {
      float x, y;
      dotPos(dotA, x, y);
      fillCircleAA(x, y, 5.5f, C_ACCENT, 32);
      snprintf(buf, sizeof(buf), "%s, %d %s", DAYS[t.tm_wday], t.tm_mday, MONTHS[t.tm_mon]);
      textC(buf, CY - 80, F_BODY, C_DIM);
      strftime(buf, sizeof(buf), "%H:%M", &t);
      textC(buf, CY + 46, F_TIME, C_TEXT);
    } else {
      textC("час не задано", CY - 80, F_BODY, C_DIM);
      textC("--:--", CY + 46, F_TIME, C_FAINT);
    }
    drawBatteryLine(CY + 92);
    if (unread) fillCircleAA(CX, CY + 124, 4, C_ACCENT, 32);
  }
  void drawBatteryLine(int y) {
    char b[12];
    if (bat.pct >= 0) snprintf(b, sizeof(b), "%d%%", bat.pct);
    else strcpy(b, "USB");
    uint16_t col = bat.charging ? C_GOOD : (bat.pct >= 0 && bat.pct < 15 ? C_WARN : C_DIM);
    int w = textW(b, F_BODY), x = CX - w / 2 + (bat.charging ? 7 : 0);
    if (bat.charging) drawBolt(x - 12, y - 7, 1.0f, col);
    textAt(b, x, y, F_BODY, col, 0);
  }
  void drawAnalog(struct tm &t, bool ok) {
    char buf[16];
    for (int i = 0; i < 12; i++) {
      float a = i * 30 * DEG_TO_RAD, sa = sinf(a), ca = cosf(a);
      bool major = i % 3 == 0;
      lineAA(CX + sa * (major ? 196 : 204), CY - ca * (major ? 196 : 204), CX + sa * 218, CY - ca * 218, major ? 4 : 2.5f,
             major ? C_TEXT : RGB565(100, 100, 100), 32);
    }
    if (bat.pct >= 0) snprintf(buf, sizeof(buf), "%d%%", bat.pct);
    else strcpy(buf, "USB");
    textC(buf, CY - 80, F_SMALL, bat.charging ? C_GOOD : C_DIM);
    if (ok) {
      snprintf(buf, sizeof(buf), "%s %d", DAYS[t.tm_wday], t.tm_mday);
      textC(buf, CY + 92, F_SMALL, C_DIM);
      drawHand(((t.tm_hour % 12) + t.tm_min / 60.0f) * 30, 112, 16, 8, C_TEXT);
      drawHand(t.tm_min * 6.0f, 178, 16, 5, C_TEXT);
      drawHand(shownSec * 6.0f, 198, 36, 2.2f, C_ACCENT);
    }
    fillCircleAA(CX, CY, 7, C_TEXT, 32);
    fillCircleAA(CX, CY, 3.5f, C_ACCENT, 32);
    if (unread) fillCircleAA(CX, CY + 124, 4, C_ACCENT, 32);
  }
  void draw() {
    struct tm t;
    bool ok = getNow(t);
    if (cfg.face == 1) drawAnalog(t, ok);
    else drawDigital(t, ok);
  }
  void onUp(int x, int y, int dx, int dy, float vx, float vy, bool tap) {
    if (tap) return;
    if (abs(dx) > abs(dy)) {
      if (dx < -60 || vx < -600) navPush(scrApps, TR_SLIDE_L);
      else if (dx > 60 || vx > 600) navPush(appScr[6], TR_SLIDE_R);
    } else if (dy > 60 && y - dy < 170) {
      navPush(scrQuick, TR_SLIDE_D);
    } else if (dy < -60) {
      navPush(scrApps, TR_SLIDE_U);
    }
  }
  void onLong(int x, int y) {
    cfg.face = (cfg.face + 1) % 2;
    saveCfg();
    lastMin = -1;
    invalAll();
  }
};

// ---------------- icons (stroke glyphs) ----------------
void drawWifiIcon(float cx, float cy, uint16_t col) {
  fillCircleAA(cx, cy, 2.2f, col, 32);
  arcAA(cx, cy, 6.5f, 2.2f, 315, 405, col, 32);
  arcAA(cx, cy, 11.5f, 2.2f, 315, 405, col, 32);
  arcAA(cx, cy, 16.5f, 2.2f, 315, 405, col, 32);
}
void drawGlyph(int id, float cx, float cy, float s, uint16_t col, uint16_t hole) {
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
      fillCircleAA(cx, cy, 4 * s, col, 32);
      break;
    case 2:  // level
      ringAA(cx, cy, 18 * s, 3 * s, col, 32);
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
      break;
    case 5:  // bulb
      fillCircleAA(cx, cy - 5 * s, 11 * s, col, 32);
      rrectAA(cx, cy + 8 * s, 5 * s, 4 * s, 1.5f * s, col, 32);
      lineAA(cx - 4 * s, cy + 15 * s, cx + 4 * s, cy + 15 * s, 3 * s, col, 32);
      break;
    case 6:  // speech bubble
      rrectAA(cx, cy - 3 * s, 17 * s, 12 * s, 7 * s, col, 32);
      lineAA(cx - 6 * s, cy + 6 * s, cx - 12 * s, cy + 16 * s, 5 * s, col, 32);
      for (int k = -1; k <= 1; k++) fillCircleAA(cx + k * 7 * s, cy - 3 * s, 2.3f * s, hole, 32);
      break;
    case 7:  // info
      fillCircleAA(cx, cy - 13 * s, 3.8f * s, col, 32);
      lineAA(cx, cy - 3 * s, cx, cy + 15 * s, 6 * s, col, 32);
      break;
  }
}

// ---------------- curved list ----------------
class ListScreen : public Screen {
 public:
  float scroll = 0, vel = 0, scroll0 = 0;
  bool dragging = false, anim = false;
  uint32_t lastT = 0;
  const int SP = 70;
  virtual int count() = 0;
  virtual String title(int i) = 0;
  virtual String sub(int i) { return ""; }
  virtual void activate(int i, int x, int y) {}
  virtual const char *header() { return ""; }
  virtual void drawItem(int i, float y, float k, bool focus) {
    String t = title(i), s = sub(i);
    if (focus) {
      if (s.length()) {
        textC(t.c_str(), (int)y + 2, F_TITLE, C_TEXT);
        textC(s.c_str(), (int)y + 28, F_SMALL, C_ACCENT);
      } else {
        textC(t.c_str(), (int)y + 9, F_TITLE, C_TEXT);
      }
    } else {
      uint16_t c = fadeTo(C_DIM, k);
      if (s.length()) {
        textC(t.c_str(), (int)y, F_BODY, c);
        textC(s.c_str(), (int)y + 20, F_SMALL, fadeTo(RGB565(85, 85, 85), k));
      } else {
        textC(t.c_str(), (int)y + 7, F_BODY, c);
      }
    }
  }
  void enter() {
    scroll = 0;
    vel = 0;
    anim = dragging = false;
  }
  float maxScroll() { return (float)Px::imax(0, (count() - 1) * SP); }
  void invalList() { inval(CX - 222, 14, CX + 222, H - 14); }
  void draw() {
    int n = count();
    for (int i = 0; i < n; i++) {
      float y = CY + i * SP - scroll, dist = fabsf(y - CY);
      if (dist > 240) continue;
      float k = dist / 232.0f;
      drawItem(i, y, Px::clampf(1 - k * k, 0, 1), dist < SP / 2);
    }
    const char *hd = header();
    if (hd[0] && scroll < 60) textC(hd, 52, F_SMALL, fadeTo(C_DIM, 1 - scroll / 60));
    float mx = maxScroll();
    if (mx > 0) {
      arcAA(CX, CY, 224, 2.5f, 64, 116, C_FAINT, 32);
      float a = 64 + Px::clampf(scroll / mx, 0, 1) * 40;
      arcAA(CX, CY, 224, 3.5f, a, a + 12, C_ACCENT, 32);
    }
  }
  void onDown(int x, int y) {
    dragging = true;
    anim = false;
    vel = 0;
    scroll0 = scroll;
  }
  void onDrag(int x, int y, int dx, int dy) {
    if (abs(dx) > abs(dy) * 1.4f && abs(dx) > 40) return;  // horizontal: a back swipe
    float s = scroll0 - dy, mx = maxScroll();
    if (s < 0) s *= 0.35f;
    else if (s > mx) s = mx + (s - mx) * 0.35f;
    scroll = s;
    invalList();
  }
  void onUp(int x, int y, int dx, int dy, float vx, float vy, bool tap) {
    dragging = false;
    lastT = millis();
    if (tap) {
      int idx = (int)lroundf((y - CY + scroll) / SP);
      if (idx >= 0 && idx < count() && fabsf(CY + idx * SP - scroll - y) < 36) activate(idx, x, y);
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
    float mx = maxScroll(), tgt;
    if (scroll < 0 || scroll > mx) {
      tgt = scroll < 0 ? 0 : mx;
      vel = 0;
    } else if (fabsf(vel) > 60) {
      scroll += vel * dt;
      vel *= powf(0.05f, dt);
      invalList();
      return false;
    } else {
      tgt = Px::clampf(roundf(scroll / SP) * SP, 0, mx);
    }
    scroll += (tgt - scroll) * fminf(1, dt * 14);
    if (fabsf(tgt - scroll) < 0.5f) { scroll = tgt; anim = false; }
    invalList();
    return false;
  }
};

class AppsScreen : public ListScreen {
 public:
  const char *name() { return "apps"; }
  int count() { return NAPPS; }
  String title(int i) { return APPS[i].name; }
  void drawItem(int i, float y, float k, bool focus) {
    float ix = CX - 100;
    if (focus) {
      fillCircleAA(ix, y, 24, C_ACCENT, 32);
      drawGlyph(i, ix, y, 0.62f, 0, C_ACCENT);
      textAt(APPS[i].name, (int)ix + 40, (int)y + 9, F_TITLE, C_TEXT, 0);
    } else {
      uint16_t c = fadeTo(C_DIM, k);
      ringAA(ix, y, 17, 2, fadeTo(RGB565(70, 70, 70), k), 32);
      drawGlyph(i, ix, y, 0.42f, c, 0);
      textAt(APPS[i].name, (int)ix + 32, (int)y + 7, F_BODY, c, 0);
    }
  }
  void activate(int i, int x, int y) { navPush(appScr[i], TR_ZOOM_IN); }
};

// ---------------- quick panel ----------------
class QuickScreen : public Screen {
 public:
  bool sliding = false;
  const char *name() { return "quick"; }
  float tx(int i) { return CX - 135 + i * 90; }
  bool isOn(int i) { return i == 0 ? cfg.wifi : i == 1 ? cfg.saver : i == 2 ? cfg.aod : false; }
  void glyph(int i, float cx, float cy, uint16_t col) {
    if (i == 0) drawWifiIcon(cx, cy + 8, col);
    else if (i == 1) {
      rrectStrokeAA(cx, cy + 2, 8, 13, 2.5f, 2, col, 32);
      rrectAA(cx, cy - 13, 3.5f, 1.5f, 1, col, 32);
      drawBolt(cx, cy + 2, 0.9f, col);
    } else if (i == 2) {
      ringAA(cx, cy, 13, 2.4f, col, 32);
      lineAA(cx, cy, cx, cy - 8, 2.4f, col, 32);
      lineAA(cx, cy, cx + 6, cy + 2, 2.4f, col, 32);
    } else {
      drawGlyph(5, cx, cy + 2, 0.62f, col, 0);
    }
  }
  float bf() { return (cfg.bright - 10) / 245.0f; }
  void draw() {
    struct tm t;
    char buf[40];
    if (getNow(t)) strftime(buf, sizeof(buf), "%H:%M", &t);
    else strcpy(buf, "--:--");
    textC(buf, CY - 110, F_TITLE, C_TEXT);
    if (bat.pct >= 0) snprintf(buf, sizeof(buf), bat.charging ? "%d%%, заряджається" : "%d%%", bat.pct);
    else strcpy(buf, "живлення USB");
    textC(buf, CY - 82, F_SMALL, C_DIM);
    static const char *L[4] = {"Wi-Fi", "Еко", "AOD", "Світло"};
    for (int i = 0; i < 4; i++) {
      bool on = isOn(i);
      if (on) fillCircleAA(tx(i), CY - 20, 30, C_ACCENT, 32);
      else ringAA(tx(i), CY - 20, 30, 2, RGB565(70, 70, 70), 32);
      glyph(i, tx(i), CY - 20, on ? 0 : C_DIM);
      textAt(L[i], tx(i), CY + 30, F_SMALL, on ? C_TEXT : C_DIM, 1);
    }
    drawGlyph(0, CX - 70, CY + 76, 0.36f, C_DIM, 0);
    textAt("Налаштування", CX - 54, CY + 82, F_SMALL, C_DIM, 0);
    float a1 = 140 + bf() * 80;
    arcAA(CX, CY, 210, 6, 140, 220, C_FAINT, 32);
    arcAA(CX, CY, 210, 6, 140, a1 + 0.01f, C_ACCENT, 32);
    float r = a1 * DEG_TO_RAD;
    fillCircleAA(CX + sinf(r) * 210, CY - cosf(r) * 210, 9, C_TEXT, 32);
    textC("яскравість", CY + 160, F_SMALL, RGB565(90, 90, 90));
  }
  bool onSlider(int x, int y) { return hypotf(x - CX, y - CY) > 150 && y > CY + 90; }
  void setFromXY(int x, int y) {
    float ang = atan2f(x - CX, -(y - CY)) * RAD_TO_DEG;
    if (ang < 0) ang += 360;
    float f = Px::clampf((ang - 140) / 80.0f, 0, 1);
    f = 1 - f;  // left end (220 deg) is the dark end
    int v = 10 + (int)(f * 245);
    if (v != cfg.bright) {
      cfg.bright = v;
      inval(CX - 175, CY + 120, CX + 175, H);
    }
  }
  void onDown(int x, int y) {
    sliding = onSlider(x, y);
    if (sliding) setFromXY(x, y);
  }
  void onDrag(int x, int y, int dx, int dy) {
    if (sliding) setFromXY(x, y);
  }
  void onUp(int x, int y, int dx, int dy, float vx, float vy, bool tap) {
    if (sliding) {
      sliding = false;
      saveCfg();
      return;
    }
    if (tap) {
      for (int i = 0; i < 4; i++)
        if (hypotf(x - tx(i), y - (CY - 20)) < 40) {
          if (i == 0) { cfg.wifi = !cfg.wifi; wifiApplyReq = true; }
          else if (i == 1) { cfg.saver = !cfg.saver; wifiApplyReq = true; }
          else if (i == 2) cfg.aod = !cfg.aod;
          else { navPush(appScr[5], TR_ZOOM_IN); return; }
          saveCfg();
          invalCircle(tx(i), CY - 20, 34);
          inval((int)tx(i) - 40, CY + 14, (int)tx(i) + 40, CY + 36);
          return;
        }
      if (abs(y - (CY + 76)) < 24 && abs(x - CX) < 110) navPush(appScr[0], TR_ZOOM_IN);
      return;
    }
    if (dy < -50 || vy < -500) navPop();
  }
};

// ---------------- arc value picker ----------------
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
    float a1 = 210 + frac() * 300;
    arcAA(CX, CY, 198, 6, 210, 510, C_FAINT, 32);
    arcAA(CX, CY, 198, 6, 210, a1 + 0.01f, C_ACCENT, 32);
    float ra = a1 * DEG_TO_RAD;
    fillCircleAA(CX + sinf(ra) * 198, CY - cosf(ra) * 198, 11, C_TEXT, 32);
    textC(ttl, CY - 70, F_BODY, C_DIM);
    char b[12];
    snprintf(b, sizeof(b), "%d", val);
    int w1 = textW(b, F_NUM), w2 = textW(unit, F_BODY), x = CX - (w1 + 6 + w2) / 2;
    textAt(b, x, CY + 25, F_NUM, C_TEXT, 0);
    textAt(unit, x + w1 + 6, CY + 25, F_BODY, C_DIM, 0);
    textC("Готово", CY + 112, F_BODY, C_ACCENT);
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
      invalAll();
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

class SettingsScreen : public ListScreen {
 public:
  const char *name() { return "settings"; }
  const char *header() { return "Налаштування"; }
  int count() { return 12; }
  String title(int i) {
    static const char *T[12] = {"Яскравість", "Вимкнення екрана", "Завжди на екрані", "Циферблат", "Колір", "Wi-Fi",
                                "Налаштувати Wi-Fi", "Економія енергії", "Анімації", "Автоповорот", "Про пристрій", "Перезавантажити"};
    return T[i];
  }
  String sub(int i) {
    switch (i) {
      case 0: return String(cfg.bright * 100 / 255) + "%";
      case 1: return cfg.timeout < 60 ? String(cfg.timeout) + " с" : String(cfg.timeout / 60) + " хв";
      case 2: return onOff(cfg.aod);
      case 3: return cfg.face ? "аналоговий" : "цифровий";
      case 4: return ACC_NAMES[cfg.accent % NACC];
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
        navPush(scrPicker, TR_ZOOM_IN);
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
      case 4: cfg.accent = (cfg.accent + 1) % NACC; break;
      case 5: cfg.wifi = !cfg.wifi; wifiApplyReq = true; break;
      case 6: navPush(scrWifi, TR_SLIDE_L); return;
      case 7: cfg.saver = !cfg.saver; wifiApplyReq = true; break;
      case 8: cfg.anim = !cfg.anim; break;
      case 9:
        cfg.autorot = !cfg.autorot;
        if (!cfg.autorot) dispAng = 0;
        break;
      case 10: navPush(scrAbout, TR_SLIDE_L); return;
      case 11:
        showScreen("Перезапуск", "", C_ACCENT);
        delay(300);
        ESP.restart();
    }
    saveCfg();
    invalAll();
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
    static const char *T[10] = {"Версія", "Оновлення", "IP-адреса", "Wi-Fi", "Батарея", "Карта пам'яті", "Пам'ять", "Час роботи", "Екран", "Назва"};
    return T[i];
  }
  String sub(int i) {
    char b[56];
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
        snprintf(b, sizeof(b), "%u к/с, найдовший кадр %u мс", (unsigned)fps, (unsigned)(worstShown / 1000));
        return b;
      default: return devId;
    }
  }
  void activate(int i, int x, int y) {
    if (i == 1) {
      updNow = true;
      updMsg = "перевіряю...";
      invalList();
    }
  }
  bool tick(uint32_t now) {
    ListScreen::tick(now);
    if (now - lastRefresh > 2000) {
      lastRefresh = now;
      invalList();
    }
    return false;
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
    if (utf8Len(t) > 18) {
      int n = 0;
      size_t k = 0;
      for (; k < t.length(); k++)
        if ((t[k] & 0xC0) != 0x80 && ++n > 17) break;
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
  void enter() { unread = 0; }
  void draw() {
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
  navPush(scrMsgView, TR_ZOOM_IN);
}

void addMessage(const String &text, const String &from) {
  for (int i = 9; i > 0; i--) msgs[i] = msgs[i - 1];
  msgs[0].text = text;
  msgs[0].from = from;
  msgs[0].at = time(nullptr);
  if (msgCount < 10) msgCount++;
  unread++;
  wakeScreen();
  ((MsgViewScreen *)scrMsgView)->idx = 0;
  if (top() == scrMsgView) {
    unread = 0;
    invalAll();
  } else {
    navPush(scrMsgView, TR_ZOOM_IN);
  }
}

// ---------------- stopwatch ----------------
void playPause(float cx, float cy, bool running, uint16_t col) {
  if (running) {
    rrectAA(cx - 6, cy, 3, 10, 1.5f, col, 32);
    rrectAA(cx + 6, cy, 3, 10, 1.5f, col, 32);
  } else {
    lineAA(cx - 5, cy - 10, cx - 5, cy + 10, 3, col, 32);
    lineAA(cx - 5, cy - 10, cx + 10, cy, 3, col, 32);
    lineAA(cx - 5, cy + 10, cx + 10, cy, 3, col, 32);
    fillCircleAA(cx - 1, cy, 5, col, 32);
  }
}

class StopwatchScreen : public Screen {
 public:
  bool running = false;
  uint32_t t0 = 0, acc = 0, lastDraw = 0;
  float shownA = 0;
  const char *name() { return "stopwatch"; }
  uint32_t elapsed() { return acc + (running ? millis() - t0 : 0); }
  bool keepAwake() { return running; }
  float arcA() { return (elapsed() % 60000) * 0.006f; }
  void draw() {
    for (int i = 0; i < 60; i++) {
      float a = i * 6 * DEG_TO_RAD;
      fillCircleAA(CX + sinf(a) * 210, CY - cosf(a) * 210, i % 5 ? 1.2f : 2, i % 5 ? C_FAINT : RGB565(90, 90, 90), 32);
    }
    uint32_t e = elapsed();
    shownA = arcA();
    if (e) arcAA(CX, CY, 210, 4, 0, fmaxf(shownA, 0.5f), C_ACCENT, 32);
    char b[16];
    snprintf(b, sizeof(b), "%02u:%02u", (unsigned)(e / 60000), (unsigned)(e / 1000 % 60));
    textC(b, CY + 10, F_NUM, C_TEXT);
    snprintf(b, sizeof(b), "%02u", (unsigned)(e / 10 % 100));
    textC(b, CY + 56, F_NUM2, C_DIM);
    textC("Секундомір", CY - 70, F_SMALL, C_DIM);
    ringAA(CX - 64, CY + 126, 30, 2, RGB565(70, 70, 70), 32);
    rrectAA(CX - 64, CY + 126, 8, 8, 2, C_DIM, 32);
    fillCircleAA(CX + 64, CY + 126, 30, C_ACCENT, 32);
    playPause(CX + 64, CY + 126, running, 0);
  }
  bool tick(uint32_t now) {
    if (running && now - lastDraw >= 40) {
      lastDraw = now;
      inval(CX - 120, CY - 46, CX + 120, CY + 62);
      float a = arcA();
      invalArc(210, 6, shownA, a);
    }
    return false;
  }
  void onUp(int x, int y, int dx, int dy, float vx, float vy, bool tap) {
    if (!tap) { trySwipeBack(dx, dy); return; }
    if (hypotf(x - (CX - 64), y - (CY + 126)) < 44) {
      running = false;
      acc = 0;
    } else if (hypotf(x - (CX + 64), y - (CY + 126)) < 44 || hypotf(x - CX, y - CY) < 110) {
      if (running) { acc += millis() - t0; running = false; }
      else { t0 = millis(); running = true; }
    }
    invalAll();
  }
};

// ---------------- timer ----------------
class TimerScreen : public Screen {
 public:
  bool dragging = false;
  uint32_t lastDraw = 0;
  float shownA = 0;
  bool flashOn = false;
  const char *name() { return "timer"; }
  bool keepAwake() { return tmr.done; }
  bool setting() { return !tmr.running && tmr.remain == 0; }
  uint32_t remaining() {
    if (tmr.running) return (int32_t)(tmr.endAt - millis()) > 0 ? tmr.endAt - millis() : 0;
    return tmr.remain ? tmr.remain : (uint32_t)tmr.setMin * 60000;
  }
  float arcA() {
    if (setting()) return tmr.setMin * 6.0f;
    return fmaxf(0.5f, remaining() / (tmr.setMin * 60000.0f) * 360);
  }
  void draw() {
    if (tmr.done) {
      if (flashOn) fillRectC(0, 0, W, H, C_ACCENT);
      textC("Час!", CY + 12, F_TITLE, flashOn ? 0 : C_ACCENT);
      textC("торкнись, щоб зупинити", CY + 52, F_SMALL, flashOn ? 0 : C_DIM);
      return;
    }
    char b[16];
    uint32_t rem = remaining();
    shownA = arcA();
    arcAA(CX, CY, 204, 6, 0, 360, C_FAINT, 32);
    arcAA(CX, CY, 204, 6, 0, shownA, C_ACCENT, 32);
    if (setting()) {
      float r = shownA * DEG_TO_RAD;
      fillCircleAA(CX + sinf(r) * 204, CY - cosf(r) * 204, 11, C_TEXT, 32);
      textC("крути коло", CY - 62, F_SMALL, C_DIM);
    } else {
      textC(tmr.running ? "залишилось" : "пауза, утримуй щоб скинути", CY - 62, F_SMALL, C_DIM);
    }
    uint32_t s = (rem + 999) / 1000;
    snprintf(b, sizeof(b), "%02u:%02u", (unsigned)(s / 60), (unsigned)(s % 60));
    textC(b, CY + 22, F_NUM, C_TEXT);
    fillCircleAA(CX, CY + 122, 30, C_ACCENT, 32);
    playPause(CX, CY + 122, tmr.running, 0);
  }
  bool tick(uint32_t now) {
    if (tmr.done) {
      bool ph = (now / 400) % 2;
      if (ph != flashOn) { flashOn = ph; invalAll(); }
      return false;
    }
    if (tmr.running && now - lastDraw >= 200) {
      lastDraw = now;
      inval(CX - 120, CY - 30, CX + 120, CY + 30);
      float a = arcA();
      invalArc(204, 7, a, shownA);
    }
    return false;
  }
  void setFromXY(int x, int y) {
    float ang = atan2f(x - CX, -(y - CY)) * RAD_TO_DEG;
    if (ang < 0) ang += 360;
    int m = Px::imax(1, Px::imin(60, (int)lroundf(ang / 6)));
    if (m != tmr.setMin) { tmr.setMin = m; invalAll(); }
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
    if (tmr.done) { tmr.done = false; invalAll(); return; }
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
      invalAll();
    }
  }
  void onLong(int x, int y) {
    tmr.running = tmr.done = false;
    tmr.remain = 0;
    invalAll();
  }
};

// ---------------- level ----------------
class LevelScreen : public Screen {
 public:
  float fx = 0, fy = 0, bxs = CX, bys = CY;
  uint32_t last = 0;
  const char *name() { return "level"; }
  bool keepAwake() { return true; }
  bool lockOrient() { return true; }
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
    float px = -fx * 260, py = -fy * 260, m = hypotf(px, py);
    if (m > 175) { px *= 175 / m; py *= 175 / m; }
    if (fabsf(CX + px - bxs) > 0.4f || fabsf(CY + py - bys) > 0.4f) {
      invalCircle(bxs, bys, 34);
      bxs = CX + px;
      bys = CY + py;
      invalCircle(bxs, bys, 34);
      inval(CX - 70, CY + 160, CX + 70, CY + 196);
    }
    return false;
  }
  void draw() {
    ringAA(CX, CY, 70, 1.5f, C_FAINT, 32);
    ringAA(CX, CY, 140, 1.5f, C_FAINT, 32);
    ringAA(CX, CY, 205, 1.5f, C_FAINT, 32);
    lineAA(CX - 205, CY, CX + 205, CY, 1.2f, C_FAINT, 32);
    lineAA(CX, CY - 205, CX, CY + 205, 1.2f, C_FAINT, 32);
    float ang = asinf(Px::clampf(hypotf(fx, fy), 0, 1)) * RAD_TO_DEG;
    uint16_t col = ang < 1.0f ? C_GOOD : C_ACCENT;
    ringAA(bxs, bys, 30, 3, col, 32);
    fillCircleAA(bxs, bys, 4, col, 32);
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
    fillRectC(0, 0, W, H, C[idx]);
    textC("торкнись: колір", CY + 185, F_SMALL, RGB565(110, 110, 110));
  }
  void onUp(int x, int y, int dx, int dy, float vx, float vy, bool tap) {
    if (tap) { idx = (idx + 1) % 3; invalAll(); }
    else trySwipeBack(dx, dy);
  }
};

class MazeScreen : public Screen {
 public:
  const char *name() { return "maze"; }
  bool direct() { return true; }
  bool keepAwake() { return true; }
  bool handlesBoot() { return true; }
  bool lockOrient() { return true; }
  void enter() {
    dispAng = 0;
    mazeEnter();
  }
  void leave() { invalAll(); }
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
  int lastState = -1;
  const char *name() { return "wifi"; }
  void enter() { portalReq = true; lastState = -1; }
  void leave() { portalStopReq = true; }
  int state() { return portalActive ? 1 : (WiFi.status() == WL_CONNECTED ? 2 : 0); }
  bool tick(uint32_t now) {
    if (now - last > 500) {
      last = now;
      int s = state();
      if (s != lastState) { lastState = s; return true; }
    }
    return false;
  }
  void draw() {
    textC("Wi-Fi", CY - 118, F_TITLE, C_TEXT);
    if (!portalActive && WiFi.status() == WL_CONNECTED) {
      textC("Підключено", CY - 30, F_BODY, C_GOOD);
      textC(WiFi.SSID().c_str(), CY + 2, F_BODY, C_TEXT);
      textC(WiFi.localIP().toString().c_str(), CY + 30, F_SMALL, C_DIM);
      return;
    }
    textC("На телефоні підключись", CY - 62, F_BODY, C_DIM);
    textC("до мережі", CY - 36, F_BODY, C_DIM);
    textC(apName.c_str(), CY + 4, F_TITLE, C_ACCENT);
    textC("і вибери свій Wi-Fi", CY + 50, F_BODY, C_DIM);
    textC("торкнись, щоб вийти", CY + 120, F_SMALL, RGB565(85, 85, 85));
  }
  void onUp(int x, int y, int dx, int dy, float vx, float vy, bool tap) {
    if (tap) navPop();
    else trySwipeBack(dx, dy);
  }
};

void drawUpdate() {
  textC("Оновлення", CY - 50, F_TITLE, C_TEXT);
  textC(updVer.c_str(), CY - 22, F_SMALL, C_DIM);
  arcAA(CX, CY, 204, 6, 0, 360, C_FAINT, 32);
  if (updPct > 0) arcAA(CX, CY, 204, 6, 0, updPct * 3.6f, C_ACCENT, 32);
  char b[12];
  snprintf(b, sizeof(b), "%d%%", updPct);
  textC(b, CY + 36, F_NUM2, C_ACCENT);
  textC(updState == 1 ? "качаю на карту" : updState == 2 ? "записую" : "готово, перезапуск", CY + 74, F_SMALL, C_DIM);
}

void openByKey(const String &k) {
  wakeScreen();
  if (k == "home" || k == "face") { navHome(); return; }
  if (k == "apps" || k == "hub") { doNav(NAV_HOME, nullptr, TR_NONE); doNav(NAV_PUSH, scrApps, TR_SLIDE_L); return; }
  if (k == "quick") { doNav(NAV_HOME, nullptr, TR_NONE); doNav(NAV_PUSH, scrQuick, TR_SLIDE_D); return; }
  for (int i = 0; i < NAPPS; i++)
    if (k == APPS[i].key) {
      if (top() == appScr[i]) return;
      navPush(appScr[i], TR_ZOOM_IN);
    }
}

// keep the UI upright however the puck is turned (tracked from the accelerometer)
void orientTick(uint32_t now) {
  static uint32_t last = 0;
  static float drawnAng = 0;
  static bool turning = false;
  if (!screenOn || now - last < 40) return;
  last = now;
  bool lock = top()->lockOrient() || !cfg.autorot || !imuOk;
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
  if (moved > 0.012f) {
    drawnAng = a;
    if (!top()->direct()) invalAll();
  }
}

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

  updVer = "версія " + ver;
  updPct = 0;
  updState = 1;
  if (!http.begin(tls, base + "esp_hub.ino.bin")) { updMsg = "помилка адреси"; updState = 0; return false; }
  code = http.GET();
  if (code != 200) { updMsg = "bin: HTTP " + String(code); http.end(); updState = 0; return false; }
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
            updPct = len > 0 ? (int)(100.0 * got / len) : 0;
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
          updPct = 0;
          updState = 2;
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
      updState = 2;
      size_t w = Update.writeStream(*st);
      ok = (len < 0 || w == (size_t)len) && Update.end(true);
      if (!ok) updMsg = String("помилка: ") + Update.errorString();
    } else {
      updMsg = "не вдалося почати запис";
    }
    http.end();
  }
  if (ok) {
    updPct = 100;
    updState = 3;
    delay(1500);
    ESP.restart();
  }
  updState = 0;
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
  d["worst_ms"] = worstShown / 1000.0;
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
  const uint16_t *src = top()->direct() ? fb : front;
  for (int y0 = 0; y0 < H; y0 += 8) {
    int nr = Px::imin(8, H - y0);
    memcpy(rows, &src[y0 * W], nr * W * 2);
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
    postCmd(web.arg("b") == "pwr" ? CMD_PWR : CMD_BACK, "");
    web.send(200, "text/plain", "ok");
  });
  web.on("/wake", []() { postCmd(CMD_WAKE, ""); web.send(200, "text/plain", "ok"); });
  web.on("/app", []() { postCmd(CMD_APP, web.arg("name")); web.send(200, "text/plain", "ok"); });
  web.on("/text", []() { postCmd(CMD_TEXT, web.arg("t")); web.send(200, "text/plain", "ok"); });
  web.on("/bright", []() {
    cfg.bright = Px::imin(255, Px::imax(10, web.arg("v").toInt()));
    saveCfg();
    postCmd(CMD_WAKE, "");
    web.send(200, "text/plain", "ok");
  });
  web.on("/settime", []() {
    long t = web.arg("t").toInt();
    if (t > 1700000000) {
      struct timeval tv = {(time_t)t, 0};
      settimeofday(&tv, nullptr);
      rtcWrite((time_t)t);
      postCmd(CMD_REFRESH, "");
    }
    web.send(200, "text/plain", t > 1700000000 ? "OK" : "bad time");
  });
  web.on("/cfg", []() {
    if (web.hasArg("face")) cfg.face = web.arg("face").toInt() % 2;
    if (web.hasArg("accent")) cfg.accent = web.arg("accent").toInt() % NACC;
    if (web.hasArg("timeout")) cfg.timeout = Px::imax(5, web.arg("timeout").toInt());
    if (web.hasArg("aod")) cfg.aod = web.arg("aod").toInt();
    if (web.hasArg("anim")) cfg.anim = web.arg("anim").toInt();
    if (web.hasArg("saver")) cfg.saver = web.arg("saver").toInt();
    if (web.hasArg("tswap")) cfg.tswap = web.arg("tswap").toInt();
    if (web.hasArg("tfx")) cfg.tfx = web.arg("tfx").toInt();
    if (web.hasArg("tfy")) cfg.tfy = web.arg("tfy").toInt();
    if (web.hasArg("autorot")) cfg.autorot = web.arg("autorot").toInt();
    if (web.hasArg("spi")) prefs.putUChar("spi", Px::imin(80, Px::imax(20, web.arg("spi").toInt())));
    saveCfg();
    postCmd(CMD_REFRESH, "");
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
    sdOk = sdMount(true);
    web.send(200, "text/plain", sdOk ? "OK: карта відформатована і змонтована" : "Не вдалося: " + sdCardInfo());
  });
  web.on("/update", HTTP_POST,
    []() {
      bool ok = webOtaOk && !Update.hasError();
      web.send(200, "text/plain", ok ? "OK, перезапуск..." : (webOtaOk ? "Помилка оновлення" : "Невірний пароль"));
      if (ok) {
        updState = 3;
        delay(800);
        ESP.restart();
      }
      updState = 0;
    },
    []() {
      HTTPUpload &up = web.upload();
      if (up.status == UPLOAD_FILE_START) {
        webOtaOk = (web.arg("p") == OTA_PASS);
        if (!webOtaOk) return;
        updVer = "з веб-сторінки";
        updPct = 0;
        updState = 2;
        if (!Update.begin(UPDATE_SIZE_UNKNOWN)) webOtaOk = false;
      } else if (up.status == UPLOAD_FILE_WRITE && webOtaOk) {
        if (Update.write(up.buf, up.currentSize) != up.currentSize) webOtaOk = false;
        updPct = Px::imin(99, (int)(up.totalSize / 20000));
      } else if (up.status == UPLOAD_FILE_END && webOtaOk) {
        if (!Update.end(true)) webOtaOk = false;
        updPct = 100;
      }
    });
}

void otaSetup() {
  ArduinoOTA.setHostname(devId.c_str());
  ArduinoOTA.setPassword(OTA_PASS);
  ArduinoOTA.onStart([]() { updVer = "з Arduino IDE"; updPct = 0; updState = 2; });
  ArduinoOTA.onProgress([](unsigned int done, unsigned int total) { updPct = total ? (int)(100.0 * done / total) : 0; });
  ArduinoOTA.onEnd([]() { updState = 3; });
  ArduinoOTA.onError([](ota_error_t e) { updState = 0; });
  ArduinoOTA.begin();
  otaStarted = true;
}

// ======================================================================
// Network task (core 0): Wi-Fi, web page, OTA, updates, battery. Never blocks the UI.
// ======================================================================
void netTask(void *arg) {
  uint32_t lastBat = 0, nextUpd = 60000;
  for (;;) {
    uint32_t now = millis();
    if (wifiApplyReq) {
      wifiApplyReq = false;
      applyWifi();
      if (WiFi.getMode() != WIFI_OFF) esp_wifi_set_ps(screenOn ? WIFI_PS_MIN_MODEM : WIFI_PS_MAX_MODEM);
    }
    if (portalReq) { portalReq = false; startPortal(); }
    if (portalStopReq) { portalStopReq = false; stopPortal(); }
    web.handleClient();
    if (otaStarted) ArduinoOTA.handle();
    if (portalActive && (wm.process() || now - portalStart > 610000)) {
      portalActive = false;
      web.begin();
    }
    if (!otaStarted && WiFi.status() == WL_CONNECTED) otaSetup();
    if (rtcSyncPending) {
      rtcSyncPending = false;
      rtcWrite(time(nullptr));
    }
    if (batReq || now - lastBat > 5000) {
      batReq = false;
      lastBat = now;
      pmuRead();
    }
    if (updNow || (int32_t)(now - nextUpd) > 0) {
      if (WiFi.status() != WL_CONNECTED) {
        if (updNow) updMsg = "немає Wi-Fi";
        updNow = false;
        nextUpd = now + 60000;
      } else {
        nextUpd = now + 600000;
        bool f = updForce;
        updNow = updForce = false;
        checkAndUpdate(f);
      }
    }
    vTaskDelay(pdMS_TO_TICKS(3));
  }
}

// ======================================================================
// Setup / loop (core 1: input, animation, drawing only)
// ======================================================================
void render() {
  Rect r = dirtyR;
  dirtyAny = false;
  uint32_t t0 = micros();
  clearFb();
  if (updState) drawUpdate();
  else top()->draw();
  drawUs = micros() - t0;
  presentRect(r);
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.printf("\n[boot] EspHub %s, reset reason %d\n", FW_VERSION, (int)esp_reset_reason());
  bootGuardBegin();
  i2cMux = xSemaphoreCreateMutex();
  Network.begin();
  Wire.begin(I2C_SDA, I2C_SCL, 400000);
  Wire.setTimeOut(50);
  pinMode(BOOT_BTN, INPUT_PULLUP);

  Preferences sp;
  sp.begin("esphub", true);
  uint32_t spiHz = (uint32_t)sp.getUChar("spi", 40) * 1000000UL;
  sp.end();
  if (!gfx->begin(spiHz)) {
    Serial.println("Display init failed");
    while (true) delay(1000);
  }
  gfx->setUTF8Print(true);
  fb = bg = gfx->getFramebuffer();
  front = (uint16_t *)ps_malloc(NPIX * 2);
  wallMask = (uint8_t *)ps_malloc(NPIX);
  stage = (uint16_t *)heap_caps_malloc(STAGE_PX * 2, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
  if (!stage) stage = (uint16_t *)malloc(STAGE_PX * 2);
  panelMux = xSemaphoreCreateMutex();
  uiQ = xQueueCreate(8, sizeof(UiCmd));
  panel->setBrightness(0);
  hwBright = 0;
  if (!front || !wallMask || !stage) {
    panel->setBrightness(150);
    Serial.println("PSRAM missing");
    while (true) delay(1000);
  }
  xTaskCreatePinnedToCore(flushTask, "flush", 4096, nullptr, 3, &flushTaskH, 0);
  DBG("display ok");

  prefs.begin("esphub", false);
  loadCfg();
  setenv("TZ", TZ_STR, 1);
  tzset();

  clearFb();
  textC("EspHub", CY + 10, F_TITLE, C_TEXT);
  fillCircleAA(CX, CY + 40, 4, C_ACCENT, 32);
  present();
  for (int b = 0; b <= cfg.bright; b += 10) { wantBright = b; delay(8); }
  curBrightF = cfg.bright;

  pmuInit();
  pmuRead();
  imuInit();
  touchInit();
  loadTilt();
  rtcBoot();
  DBG("sensors ok");

  uint64_t chip = ESP.getEfuseMac();
  char idbuf[16];
  snprintf(idbuf, sizeof(idbuf), "esp-%02x%02x%02x", (uint8_t)(chip >> 24), (uint8_t)(chip >> 32), (uint8_t)(chip >> 40));
  devId = idbuf;
  devName = prefs.getString("name", devId);
  apName = "EspHub-" + devId.substring(4);

  sdOk = sdMount(false);
  ringR[0] = 0;
  ringR[1] = 36;
  for (int r = 2; r <= RINGS; r++) ringR[r] = ringR[1] + (r - 1) * (218 - ringR[1]) / (RINGS - 1);
  makeBallSprite();

  scrFace = new FaceScreen();
  scrApps = new AppsScreen();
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
    if (resetWifi && !wifiBroken) {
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
  if (portalActive) doNav(NAV_PUSH, scrWifi, TR_SLIDE_L);
  lastInput = millis();
  invalAll();
  xTaskCreatePinnedToCore(touchTask, "touch", 3072, nullptr, 4, nullptr, 0);
  xTaskCreatePinnedToCore(netTask, "net", 16384, nullptr, 1, nullptr, 0);
  DBG("setup done");
}

void loop() {
  uint32_t now = millis();
  bootGuardTick();
  uiCmds();
  inputTick(now);
  orientTick(now);
  fadeTick(now);
  powerTick(now);
  if (tmr.running && (int32_t)(now - tmr.endAt) >= 0) {
    tmr.running = false;
    tmr.remain = 0;
    tmr.done = true;
    wakeScreen();
    if (top() != appScr[4]) navPush(appScr[4], TR_ZOOM_IN);
    invalAll();
  }
  static uint32_t lastSec = 0, lastFrame = 0;
  if (now - lastSec >= 1000) {
    lastSec = now;
    fps = frames;
    frames = 0;
    static uint8_t win = 0;
    if (++win >= 5) { win = 0; worstShown = worstUs; worstUs = 0; }
  }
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
  static int lastUpd = 0, lastPct = -1;
  if (updState != lastUpd) { lastUpd = updState; invalAll(); }
  if (updState && updPct != lastPct) { lastPct = updPct; invalAll(); }
  Screen *s = top();
  if (s->direct() && !updState) {
    s->tick(now);
    return;
  }
  if (!updState && s->tick(now)) invalAll();
  if (dirtyAny && fadePhase != 1) {
    uint32_t t = micros();
    if (lastFrame && t - lastFrame < 200000) worstUs = max(worstUs, t - lastFrame);
    lastFrame = t;
    render();
  } else {
    lastFrame = 0;
    delay(2);
  }
}
