/*
 * DM-TB4C01 Plus - ESP32 + TDA7440 + ST7735S 160x80 (landscape)
 * Spectrum / level / needle meters when idle, large pop-ups while adjusting.
 *
 * Based on DM-TB4C01-ESP32-Audio-Controller by Gabor Nemes (MIT licence).
 * Libraries: Adafruit GFX, Adafruit ST7735 (the same library also drives ST7789 panels).
 *
 * Controls
 *   Dial            adjust the selected value (volume by default)
 *   BAS / TRE / BAL select bass, treble, balance
 *   SRC             select input (press again for the next one)
 *   SRC held        change meter style
 *   PUSH            back to volume, or mute
 */
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <WiFiClient.h>
#include <base64.h>
#include <mbedtls/sha1.h>
#include <Fonts/FreeSansBold9pt7b.h>
#include <Fonts/FreeSansBold12pt7b.h>
#include <Fonts/FreeSansBold24pt7b.h>
#include <Wire.h>
#include <Preferences.h>
#include <esp_sntp.h>            // sntp_restart(): re-poll instead of waiting out the backoff
#include <HTTPClient.h>
#include <math.h>
#include <time.h>

// ---------------- WiFi debug ----------------
#define ADC_DMA 1           // 1: hardware-timed ADC via DMA (I2S0); 0: software analogRead loop
                            // works on Arduino core 3.3.6 (IDF 5.5); falls back to software if it fails
#define AUDIO_FS   20000    // samples per second, per channel, that reach the FFT
#define ADC_DECIM  4        // DMA conversions folded into each sample: trimmed mean (3 = median)
#define DMA_TOTAL_HZ (2 * ADC_DECIM * AUDIO_FS)   // conversions per second across both channels
#define OTA_ENABLE 1        // 1: accept firmware updates over WiFi
#define OTA_HOST   "audiometer"
#define OTA_PASS   "meter1234"   // empty string disables the auth handshake
#define DEBUG_WIFI 1        // 1: WiFi status page; set 0 for production
#define WIFI_SSID  ""       // leave blank to pick a network at http://192.168.4.1/wifi
#define WIFI_PASS  ""
#define AP_PASS    "meter1234"
#if DEBUG_WIFI
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#endif
#if OTA_ENABLE
#include <ArduinoOTA.h>
#include <Update.h>
#endif
#if ADC_DMA
#include <esp_adc/adc_continuous.h>
#include <esp_system.h>
#endif

// ---------------- Pins ----------------
#define TFT_CS    15
#define TFT_DC     2
#define TFT_RST    4
#define TFT_BLK   32      // SCLK 18 and MOSI 23 are the hardware SPI pins
#define PIN_SRC   33
#define PIN_BAS   27
#define PIN_TRE   14
#define PIN_BAL   13
#define PIN_PUSH  12
#define ENC_A     26
#define ENC_B     25
#define AUDIO_L   34      // swap these two if the meters are reversed
#define AUDIO_R   35
#define TDA_ADDR  0x44

// ---------------- Screen geometry: ST7735S 160x80 (landscape) ----------------
#define SCR_W 160         // the glass is 80x160; rotation 1 shows it as 160x80
#define SCR_H  80
#define TFT_SPI_HZ 27000000  // ST7735S write cycle is ~15 MHz rated; 27 MHz is quiet on screen and in the audio

// Panel and clock options: defaults here, editable on the web page, saved in NVS "ui".
#define PANEL_INVERT_DEF 0   // 1 when the glass shows a negative
#define PANEL_BGR_DEF    1   // 1 when the glass wants blue and red the other way round
#define PANEL_ROT_DEF    1   // 1 or 3; both are landscape, 3 is upside down
#define PANEL_INIT_DEF   0   // 0: 160x80 at offset 24/0, 1: 160x80 FPC at offset 26/1
uint8_t panelInvert  = PANEL_INVERT_DEF;
uint8_t panelBgr     = PANEL_BGR_DEF;
uint8_t panelRot     = PANEL_ROT_DEF;
uint8_t panelInitSel = PANEL_INIT_DEF;   // read at boot only: the init table resets the panel

// ---------------- Colours ----------------
#define COL(r,g,b) ((uint16_t)((((r)&0xF8)<<8) | (((g)&0xFC)<<3) | ((b)>>3)))
#define C_BG      COL(0,0,0)
#define C_TEXT    COL(238,242,245)
#define C_MUTED   COL(120,134,150)
#define C_TRACK   COL(34,42,54)
#define C_TEAL    COL(0,214,190)
#define C_GREEN   COL(0,210,80)
#define C_WHITE   COL(250,250,245)
#define C_FRAME   COL(18,18,22)
#define C_DIMSEG  COL(200,200,194)
#define C_AMBER   COL(255,180,30)
#define C_RED     COL(255,55,60)
#define C_ORANGE  COL(255,122,40)
#define C_BLUE    COL(70,170,255)
#define C_VIOLET  COL(185,125,255)
#define C_CREAM   COL(236,224,196)          // VU dial face
#define C_CREAM_D COL(206,190,158)          // its shadow and dead LED segments
#define PEAK_LED_LEVEL 0.78f                 // red-zone start: the LED says "in the red"
#define C_PINK    COL(255,80,200)
#define C_LIME    COL(140,230,60)
#define C_FACE    COL(255,214,150)

// ---------------- Settings ----------------
#define VOL_MIN -55
#define VOL_MAX  30
#define TONE_MAX 14
#define BAL_MAX  40
const uint32_t POPUP_VOL_MS = 1800;   // volume pop-up time
const uint32_t MENU_MS      = 5000;   // other menus fall back to volume
const uint32_t DIM_MS       = 30000;  // dim only when idle AND silent
const uint32_t SAVE_MS      = 3000;
const int BL_FULL = 255;
uint32_t radioHoldMs = 120000UL;                 // radio stays up 2 min after the last page or upload
const uint32_t AP_IDLE_MS    = 300000UL;         // the setup AP lingers longer so you can type credentials
const uint32_t WIFI_TRY_MS   = 30000UL;          // association timeout: a healthy AP joins well inside it
const uint32_t CLOCK_MS      = 30000UL;          // silence before the clock takes the screen
const uint32_t CLOCK_HOLD_MS = 45000UL;          // a screen chosen while silent owns the panel this long
const float    CLOCK_WAKE_S  = 2.5f;             // audio needed before the meters come back
const uint32_t RESYNC_MS     = 6UL * 3600UL * 1000UL;   // wake once every 6 h to re-time
#define TZ_DEF "GMT0BST,M3.5.0/1,M10.5.0/2"       // Europe/London: a POSIX TZ string, not an IANA name
#define FW_VER "2.0-" __DATE__ " " __TIME__       // stamped at build, shown by /live
char tzStr[48] = TZ_DEF;                          // editable on the web page, saved to NVS

void applyTimezone() { setenv("TZ", tzStr, 1); tzset(); }

enum Mode : uint8_t { M_VOL, M_BASS, M_TREB, M_BAL, M_SRC };
enum View : uint8_t { V_SPECTRUM, V_BARS, V_NEEDLES, V_BLOCKS, V_WATER, V_SCOPE, V_XY, V_CLOCK, V_COUNT };
uint8_t ballistics = 0;               // 0: VU (300 ms average), 1: PPM (fast attack, 20 dB in 1.7 s fall)
uint8_t scopeMs = 10;                 // scope window width in ms: 2, 5, 10 or 20

int chVol[4]  = {0,-20,-20,-20};      // what the board runs today
int volMax = 3;                       // gain ceiling in dB, set on the web page

void clampVolume() {                  // nothing may sit above the ceiling
  for (int i = 0; i < 4; i++) if (chVol[i] > volMax) chVol[i] = volMax;
}
int chBass[4] = {6,6,6,6};
int chTreb[4] = {0,0,0,0};
int balance = 0, source = 1;
bool muted = false, radioOn = true;
uint8_t mode = M_VOL, view = V_SPECTRUM;

int appliedVol = VOL_MIN;             // what the chip is set to (ramps to target)
bool hwDirty = true, saveDirty = false, popup = false, dimmed = false;
uint32_t lastTouch = 0;

uint8_t dimBright = 90;               // backlight while idle (persisted)
uint8_t wifiState = 0;                // 0 off, 1 associating, 2 station up, 3 access point up
volatile bool radioBusy = true;       // radio is starting: pause DMA while WiFi may write flash
                                      // (the ESP32 ADC ISR calls flash code, which faults with cache off)
float wxLat = 51.5072f, wxLon = -0.1276f;   // weather location, persisted; 0,0 = off
uint8_t wxUnit = 0;                  // 0: Celsius, 1: Fahrenheit
uint8_t testPat = 0;                 // diagnostic screen pattern, 0 = off
int8_t  backlightOv = -1;            // diagnostics: -1 auto, 0 off, 1 full
bool    noPush = false;              // diagnostics: stop pushing frames, hold the last one
uint8_t wxDay = 1;                     // is_day from the same forecast
uint32_t wifiSince = 0, wifiLastUse = 0, wifiNextWake = 0, radioOffAt = 0;
uint32_t rebootAt = 0;                // set by the firmware upload page, honoured in loop()
uint32_t lastSound = 0;               // last moment audio was present
bool clockMode = false;               // idle clock is showing
uint32_t clockHoldUntil = 0;          // a hand-picked screen is protected from the clock until then
uint8_t meterView = V_SPECTRUM;       // last screen that was not the clock
float clockAcc = 0;                   // seconds of audio credited towards leaving it
float soundAcc = 0;                   // sustained-audio credit: spikes never fill it

inline void noteUse() { wifiLastUse = millis(); }

#if DEBUG_WIFI
void wifiBegin();
void wifiReady();
void wifiStop();
extern String apName;
#endif

Adafruit_ST7735 tft(TFT_CS, TFT_DC, TFT_RST);
GFXcanvas16 g(SCR_W, SCR_H);          // off-screen buffer: no flicker
Preferences prefs;

// ---------------- Buttons ----------------
struct Button {
  uint8_t pin;
  bool down = false, raw = false, longDone = false;
  uint32_t tRaw = 0, tDown = 0;
  Button(uint8_t p) : pin(p) {}
  // returns 0 nothing, 1 pressed, 2 short release, 3 long hold
  uint8_t poll(uint32_t longMs) {
    uint32_t now = millis();
    bool r = digitalRead(pin) == LOW;
    if (r != raw) { raw = r; tRaw = now; }
    if (raw != down && now - tRaw > 20) {
      down = raw;
      if (down) { tDown = now; longDone = false; return 1; }
      return longDone ? 0 : 2;
    }
    if (down && !longDone && longMs && now - tDown >= longMs) { longDone = true; return 3; }
    return 0;
  }
};
Button bSrc(PIN_SRC), bBas(PIN_BAS), bTre(PIN_TRE), bBal(PIN_BAL), bPush(PIN_PUSH);

// ---------------- Audio analysis (runs on core 0) ----------------
#define FFT_N  1024                  // 19.5 Hz bins at 20 kHz
#define FFT_HOP (FFT_N / 2)          // DMA path: a new spectrum every half window
#define BANDS  14
#define SPEC_DB_RANGE 30.0f          // dB below the strongest band that still lights a segment
#define SCOPE_MAX 512                // samples kept for the scope and X-Y (20 ms at 20 kHz)
struct Meter {
  float band[BANDS];
  float l, r;          // 0..1, RMS level
  float lpk, rpk;      // 0..1, peak level (PPM ballistics)
  float corr;          // L/R phase correlation, -1..+1
  float lufs;          // short-term loudness (3 s, K-weighted), -100 = silent
  bool clipNow;        // the ADC hit its limits in this window
  float dcL, dcR;      // ADC counts, for diagnostics
  float minL, maxL, minR, maxR;   // volts, over the last FFT window
  float rmsLv, rmsRv;  // volts
  float ampTop;        // counts in the strongest band, for tuning
  bool signal;
  uint16_t scL[SCOPE_MAX], scR[SCOPE_MAX];   // triggered window for scope and X-Y
  int16_t scopeLen;               // samples in that window
  float scPkL, scPkR;             // counts about the mean, for the auto-gain
};
Meter shared = {};
portMUX_TYPE meterMux = portMUX_INITIALIZER_UNLOCKED;
volatile float sampleRate = 0;        // Hz actually achieved, for diagnostics

static uint16_t rawL[FFT_N], rawR[FFT_N];
volatile uint32_t specSeq = 0;                 // counts published spectra, for the waterfall
static float re[FFT_N], im[FFT_N], hannW[FFT_N];
static float twC[FFT_N / 2], twS[FFT_N / 2];   // FFT twiddles, filled once by the audio task

static float clamp01(float v) { return v < 0 ? 0 : (v > 1 ? 1 : v); }

// The meter tap is AC-coupled and biased to mid-range at the ADC pin, so the whole
// waveform reaches the converter and levels are true RMS about the window mean.
// Everything here is in millivolts so it survives a range change.
// Adjustable from http://<board>/setup and saved to flash.
int gateMv = 40;        // below this the bar sits at zero
int fullMv = 900;       // a full bar, 26 dB above the gate
int floorMv = 5;        // strongest bin below this leaves the spectrum dark
int attenSel = 3;       // fixed at 11 dB (3.1 V): headroom only, so it is not a setting
int oversample = 1;     // ADC reads averaged per sample point, costs sample rate

static const adc_attenuation_t attenTab[4] = {ADC_0db, ADC_2_5db, ADC_6db, ADC_11db};
static const float fullScaleMv[4] = {1100, 1500, 2200, 3100};
volatile float adcFullMv = 1500;                      // set from attenSel by the audio task
volatile bool adcRangeDirty = true;
volatile bool dmaActive = false;
volatile int samplerReq = 0;      // 0 = software analogRead, 1 = DMA
volatile bool persistDma = false;   // set by the audio task once DMA has held up, saved from loop()
volatile bool persistDmaOff = false; // set by the audio task when DMA gave up, saved from loop()
volatile int flashHold = 0;           // >0: a flash write is running; DMA must stay off
volatile uint32_t dmaOvf = 0;        // DMA pool overruns: each one is a gap in the audio

// Any NVS or firmware flash write disables the flash cache for a moment. The ESP32
// ADC DMA interrupt calls code that lives in flash (ESP-IDF issue #17526), so DMA
// must stop before any flash write starts and start again after it ends.
void pauseDmaForFlash() {
  flashHold++;
#if ADC_DMA
  uint32_t t = millis();
  while (dmaActive && millis() - t < 800) delay(1);
#endif
}
void resumeDmaAfterFlash() {
  if (flashHold > 0) flashHold--;
}

void saveUiPrefs();               // defined with the display/radio settings below
volatile uint32_t dmaWord = 0, dmaReads = 0, dmaConv = 0;
volatile uint8_t dmaChan = 0xFF;
volatile bool dmaSeen = false;

static inline float countsToMv(float counts) { return counts * adcFullMv / 4095.0f; }

// Bars are linear in decibels between the gate and full-scale points: that is what
// makes a level meter readable, because music spans some 30 dB, not a linear range.
static float levelOf(float counts) {
  float mv = countsToMv(counts);
  if (mv <= gateMv) return 0;
  float spanDb = 20.0f * log10f((float)fullMv / (float)gateMv);
  float db = 20.0f * log10f(mv / (float)gateMv);
  return clamp01(db / (spanDb > 1.0f ? spanDb : 1.0f));
}

static void fft(float *xr, float *xi, int n) {          // n must be FFT_N: the twiddles are tabulated for it
  for (int i = 1, j = 0; i < n; i++) {
    int k = n >> 1;
    for (; j & k; k >>= 1) j ^= k;
    j ^= k;
    if (i < j) { float t = xr[i]; xr[i] = xr[j]; xr[j] = t; t = xi[i]; xi[i] = xi[j]; xi[j] = t; }
  }
  for (int len = 2; len <= n; len <<= 1) {
    int half = len >> 1, step = n / len;
    for (int i = 0; i < n; i += len) {
      for (int k = 0, t = 0; k < half; k++, t += step) {
        float wr = twC[t], wi = twS[t];
        int p = i + k, q = p + half;
        float vr = xr[q] * wr - xi[q] * wi, vi = xr[q] * wi + xi[q] * wr;
        xr[q] = xr[p] - vr; xi[q] = xi[p] - vi;
        xr[p] += vr;        xi[p] += vi;
      }
    }
  }
}

#if ADC_DMA
static adc_continuous_handle_t adcH = nullptr;
static uint8_t dmaBuf[1024];
static uint32_t dLen = 0, dPos = 0;                  // bytes of dmaBuf not yet used: kept between hops
static uint16_t gL[ADC_DECIM], gR[ADC_DECIM];        // conversions of the sample being built
static int gnL = 0, gnR = 0;

// One output sample from ADC_DECIM conversions. The ESP32 converter throws the odd wild
// value, so the highest and lowest are dropped before averaging (4 reads: mean of the
// middle two; 3 reads: the median).
static inline uint16_t reduceGroup(const uint16_t *v) {
  uint32_t sum = 0;
  uint16_t lo = 0xFFFF, hi = 0;
  for (int i = 0; i < ADC_DECIM; i++) {
    sum += v[i];
    if (v[i] < lo) lo = v[i];
    if (v[i] > hi) hi = v[i];
  }
  if (ADC_DECIM >= 3) return (uint16_t)((sum - lo - hi) / (ADC_DECIM - 2));
  return (uint16_t)(sum / ADC_DECIM);
}

static void dmaReset() { dLen = dPos = 0; gnL = gnR = 0; }

// Fills n samples per channel from the continuous stream. Nothing is thrown away between
// calls (leftover bytes and a half-built sample stay in the statics above), so successive
// hops join up and the overlapping FFT windows see one unbroken waveform.
static int dmaFill(uint16_t *dstL, uint16_t *dstR, int n) {
  int got = 0, guard = 0;
  uint32_t lastData = millis();
  while (got < n) {
    if (dPos + SOC_ADC_DIGI_RESULT_BYTES > dLen) {   // buffer used up: fetch the next frame
      if (guard++ > 400) break;
      uint32_t outLen = 0;
      esp_err_t r = adc_continuous_read(adcH, dmaBuf, sizeof(dmaBuf), &outLen, 100);
      if (r != ESP_OK || !outLen) {
        if (millis() - lastData > 200) break;        // driver stalled: hand back what we have
        continue;
      }
      lastData = millis();
      dmaReads = dmaReads + 1;
      dLen = outLen;
      dPos = 0;
    }
    while (dPos + SOC_ADC_DIGI_RESULT_BYTES <= dLen && got < n) {
      uint16_t w = (uint16_t)dmaBuf[dPos] | ((uint16_t)dmaBuf[dPos + 1] << 8);
      dPos += SOC_ADC_DIGI_RESULT_BYTES;
      uint8_t ch = (w >> 12) & 0x0F;
      uint16_t v = w & 0x0FFF;
      if (!dmaSeen) {                                // keep one raw word for the setup page
        dmaWord = w;
        dmaChan = ch;
        dmaSeen = 1;
      }
      if (ch == ADC_CHANNEL_6 && gnL < ADC_DECIM) gL[gnL++] = v;
      else if (ch == ADC_CHANNEL_7 && gnR < ADC_DECIM) gR[gnR++] = v;
      else continue;
      if (gnL >= ADC_DECIM && gnR >= ADC_DECIM) {
        dstL[got] = reduceGroup(gL);
        dstR[got] = reduceGroup(gR);
        gnL = gnR = 0;
        dmaConv = dmaConv + 1;
        got++;
      }
    }
  }
  return got;
}

static bool IRAM_ATTR dmaOvfCb(adc_continuous_handle_t, const adc_continuous_evt_data_t *, void *) {
  dmaOvf = dmaOvf + 1;                               // the pool filled before it was read: a gap
  return false;
}

static bool dmaBegin() {
  if (adcH) {
    adc_continuous_stop(adcH);
    adc_continuous_deinit(adcH);
    adcH = nullptr;
  }
  adc_continuous_handle_cfg_t hc;
  memset(&hc, 0, sizeof(hc));
  hc.max_store_buf_size = 8192;                      // about 25 ms of headroom at 160 kHz
  hc.conv_frame_size = 1024;
  hc.flags.flush_pool = 1;                           // drop a backlog instead of replaying old audio
  if (adc_continuous_new_handle(&hc, &adcH) != ESP_OK) { adcH = nullptr; return false; }

  adc_digi_pattern_config_t pat[2];
  memset(pat, 0, sizeof(pat));
  pat[0].atten = (uint8_t)attenTab[attenSel]; pat[0].channel = ADC_CHANNEL_6; pat[0].unit = ADC_UNIT_1;
  pat[1].atten = (uint8_t)attenTab[attenSel]; pat[1].channel = ADC_CHANNEL_7; pat[1].unit = ADC_UNIT_1;
  pat[0].bit_width = pat[1].bit_width = SOC_ADC_DIGI_MAX_BITWIDTH;

  adc_continuous_config_t cfg;
  memset(&cfg, 0, sizeof(cfg));
  cfg.pattern_num = 2;
  cfg.adc_pattern = pat;
  cfg.sample_freq_hz = DMA_TOTAL_HZ;
  cfg.conv_mode = ADC_CONV_SINGLE_UNIT_1;
  cfg.format = ADC_DIGI_OUTPUT_FORMAT_TYPE1;
  adc_continuous_evt_cbs_t cbs;
  memset(&cbs, 0, sizeof(cbs));
  cbs.on_pool_ovf = dmaOvfCb;
  bool ok = adc_continuous_config(adcH, &cfg) == ESP_OK &&
            adc_continuous_register_event_callbacks(adcH, &cbs, nullptr) == ESP_OK;
  if (!ok) { adc_continuous_deinit(adcH); adcH = nullptr; return false; }
  dmaReset();
  return adc_continuous_start(adcH) == ESP_OK;
}
#endif

void audioTask(void *) {
  for (int i = 0; i < FFT_N; i++) hannW[i] = 0.5f - 0.5f * cosf(2.0f * (float)M_PI * i / FFT_N);  // periodic Hann
  for (int i = 0; i < FFT_N / 2; i++) {
    float a = -2.0f * (float)M_PI * i / FFT_N;
    twC[i] = cosf(a);
    twS[i] = sinf(a);
  }
  float dcL = -1, dcR = -1;
  bool primed = false;                     // the window holds unbroken audio, so a hop can reuse it

  // K-weighting for short-term loudness (ITU-R BS.1770): high shelf then high-pass,
  // designed for the actual sample rate. Energy is kept in 512-sample hops (~26 ms).
  struct Kw { float b0, b1, b2, a1, a2, z1, z2; };
  auto kwStep = [](Kw &f, float x) {
    float y = f.b0 * x + f.z1;
    f.z1 = f.b1 * x - f.a1 * y + f.z2;
    f.z2 = f.b2 * x - f.a2 * y;
    return y;
  };
  auto kwShelf = [](Kw &f, float fs) {
    float K = tanf((float)M_PI * 1681.974450955533f / fs);
    float Vh = powf(10.0f, 3.999843853973347f / 20.0f), Vb = powf(Vh, 0.4996667741545416f);
    float Q = 0.7071752369554196f, a0 = 1 + K / Q + K * K;
    f.b0 = (Vh + Vb * K / Q + K * K) / a0; f.b1 = 2 * (K * K - Vh) / a0;
    f.b2 = (Vh - Vb * K / Q + K * K) / a0; f.a1 = 2 * (K * K - 1) / a0;
    f.a2 = (1 - K / Q + K * K) / a0; f.z1 = f.z2 = 0;
  };
  auto kwHighPass = [](Kw &f, float fs) {
    float K = tanf((float)M_PI * 38.13547087602444f / fs);
    float Q = 0.5003270373238773f, a0 = 1 + K / Q + K * K;
    f.b0 = 1 / a0; f.b1 = -2 / a0; f.b2 = 1 / a0;
    f.a1 = 2 * (K * K - 1) / a0; f.a2 = (1 - K / Q + K * K) / a0; f.z1 = f.z2 = 0;
  };
  Kw kwL1, kwL2, kwR1, kwR2;
  float kwFs = 0;
  const int LU_HOPS = 118;                 // 118 x 512 samples = 3.0 s at 20 kHz
  static float luHopL[118], luHopR[118];
  int luIdx = 0, luFilled = 0;
  int luCnt = 0;
  float luAccL = 0, luAccR = 0;

#if ADC_DMA
  bool dmaReady = false;
  bool dmaSaved = false;
  uint32_t dmaGoodSince = 0;
  int dmaFails = 0;
  uint32_t rateT0 = 0, rateCnt = 0;        // measures the rate the converter really delivers
  float dmaFs = AUDIO_FS;
#endif

  float lastLvl = 0;                       // level of the frame just published
  bool quietAvg = true;                    // the extra read engages while the level is low

  for (;;) {
    // Software sampler only: a single read per point shows on quiet passages, because the
    // converter throws the odd wild conversion and one lifts a whole frame's level. Reading
    // each point twice removes it but halves the sample rate, so it only happens while the
    // level is low. The verdict follows a level that moves over about ten frames, and two
    // thresholds stop a level between them from flipping the read count. The DMA sampler
    // does not need this: its trimmed mean removes wild conversions at no cost in rate.
    int os = constrain(oversample, 1, 8);
    if (os == 1) {
      quietAvg = lastLvl < (quietAvg ? 0.45f : 0.30f);
      os = quietAvg ? 2 : 1;
    } else {
      quietAvg = false;
    }
#if ADC_DMA
    // DMA runs only when it is asked for and the radio is not starting. On the
    // original ESP32 the ADC ISR runs from RAM but calls adc_hal functions that
    // live in flash; a WiFi flash write with the cache off would fault there.
    bool dmaWant = samplerReq == 1 && !radioBusy && flashHold == 0;
    if (dmaReady && !dmaWant) {                      // switched to software, or radio wake
      adc_continuous_stop(adcH);
      adc_continuous_deinit(adcH);
      adcH = nullptr;
      dmaReady = false;
      dmaActive = false;
      primed = false;
      analogSetAttenuation(attenTab[attenSel]);
    } else if (!dmaReady && dmaWant) {               // (re)start DMA
      dmaActive = true;                              // hold off flash writes while it starts
      dmaReady = dmaBegin();
      dmaActive = dmaReady;
      primed = false;
      rateT0 = rateCnt = 0;
      dmaFs = AUDIO_FS;
      if (!dmaReady) samplerReq = 0;                 // could not start: stay on software
    }
#endif
    if (adcRangeDirty) {                             // the web page asked for a different range
      adcRangeDirty = false;
      adcFullMv = fullScaleMv[attenSel];
#if ADC_DMA
      if (dmaReady) { dmaReady = dmaBegin(); dmaActive = dmaReady; primed = false; }
      else analogSetAttenuation(attenTab[attenSel]);
#else
      analogSetAttenuation(attenTab[attenSel]);
#endif
    }
    uint32_t start = micros();
    float fs = AUDIO_FS;
    int fresh = FFT_N;                              // samples new in this window

#if ADC_DMA
    if (dmaReady) {
      // Slide the window by one hop and bring in only the new half. The first pass, and any
      // pass after a gap, refills the whole window.
      fresh = primed ? FFT_HOP : FFT_N;
      memmove(rawL, rawL + fresh, (FFT_N - fresh) * sizeof(uint16_t));
      memmove(rawR, rawR + fresh, (FFT_N - fresh) * sizeof(uint16_t));
      uint16_t *pl = rawL + FFT_N - fresh, *pr = rawR + FFT_N - fresh;
      int got = dmaFill(pl, pr, fresh);
      if (got < fresh) {                             // short read: hold the last value flat
        uint16_t l = got ? pl[got - 1] : 2048, r = got ? pr[got - 1] : 2048;
        for (int i = got; i < fresh; i++) { pl[i] = l; pr[i] = r; }
        primed = false;                              // the window has a hole: refill it next time
        if (++dmaFails > 3) {                        // driver never delivered: fall back to analogRead
          adc_continuous_stop(adcH);
          adc_continuous_deinit(adcH);
          adcH = nullptr;
          dmaReady = false;
          dmaActive = false;
          samplerReq = 0;                            // stay on the software sampler
          persistDmaOff = true;                      // and the loop task remembers it for the next boot
          analogSetAttenuation(attenTab[attenSel]);
          dmaFails = 0;
        }
      } else {
        dmaFails = 0;
        primed = true;
        uint32_t nowU = micros();
        rateCnt += fresh;
        if (!rateT0) { rateT0 = nowU; rateCnt = 0; }
        else if (nowU - rateT0 >= 2000000UL) {      // measured over 2 s, so a mis-set clock shows up
          dmaFs = rateCnt * 1e6f / (float)(nowU - rateT0);
          rateT0 = nowU;
          rateCnt = 0;
        }
        if (!dmaGoodSince) dmaGoodSince = millis();
        else if (!dmaSaved && millis() - dmaGoodSince > 60000) {   // a full minute without a hiccup
          dmaSaved = true;
          persistDma = true;                                    // the loop task writes it
        }
      }
      fs = dmaFs;
    } else
#endif
    {
      // Software path: the gap between frames is not sampled, so windows cannot overlap.
      primed = false;
      fresh = FFT_N;
      uint32_t next = start;
      for (int i = 0; i < FFT_N; i++) {
        while ((int32_t)(micros() - next) < 0) {}
        next += 50 * os;             // 20 kHz target; analogRead sets the real rate
        uint32_t sL = 0, sR = 0;
        for (int k = 0; k < os; k++) { sL += analogRead(AUDIO_L); sR += analogRead(AUDIO_R); }
        rawL[i] = sL / os;           // averaging costs sample rate but cuts ADC noise
        rawR[i] = sR / os;
      }
      fs = FFT_N * 1e6f / (float)(micros() - start);   // real rate achieved
    }
    sampleRate = fs;

    uint16_t loL = 4095, hiL = 0, loR = 4095, hiR = 0;
    float mL = 0, mR = 0;
    for (int i = 0; i < FFT_N; i++) {
      uint16_t l = rawL[i], r = rawR[i];
      if (l < loL) loL = l;
      if (l > hiL) hiL = l;
      if (r < loR) loR = r;
      if (r > hiR) hiR = r;
      mL += l; mR += r;
    }
    mL /= FFT_N; mR /= FFT_N;
    if (dcL < 0) { dcL = mL; dcR = mR; }
    dcL += 0.1f * (mL - dcL); dcR += 0.1f * (mR - dcR);

    if (fabsf(fs - kwFs) > 1.0f) {                 // (re)design the K filters when the rate changes
      kwFs = fs;
      kwShelf(kwL1, fs); kwHighPass(kwL2, fs);
      kwShelf(kwR1, fs); kwHighPass(kwR2, fs);
    }
    // The input is biased, so the window mean is the DC level: everything is AC about it.
    float sL = 0, sR = 0, sLR = 0, pkLc = 0, pkRc = 0;
    float vScale = adcFullMv / 4095.0f / 1000.0f;  // counts to volts for the loudness filter
    for (int i = 0; i < FFT_N; i++) {
      float l = rawL[i] - mL, r = rawR[i] - mR;
      sL += l * l; sR += r * r; sLR += l * r;
      if (fabsf(l) > pkLc) pkLc = fabsf(l);
      if (fabsf(r) > pkRc) pkRc = fabsf(r);
      re[i] = 0.5f * (l + r) * hannW[i];
      im[i] = 0;
      if (i >= FFT_N - fresh) {                    // only the new samples feed the loudness meter
        float yl = kwStep(kwL2, kwStep(kwL1, l * vScale));
        float yr = kwStep(kwR2, kwStep(kwR1, r * vScale));
        luAccL += yl * yl; luAccR += yr * yr;
        if (++luCnt >= 512) {
          luHopL[luIdx] = luAccL; luHopR[luIdx] = luAccR;
          luIdx = (luIdx + 1) % LU_HOPS;
          if (luFilled < LU_HOPS) luFilled++;
          luAccL = luAccR = 0; luCnt = 0;
        }
      }
    }
    float rmsL = sqrtf(sL / FFT_N), rmsR = sqrtf(sR / FFT_N);
    fft(re, im, FFT_N);

    // Log-spaced bands, 50 Hz to 0.45 fs, each at least one bin wide
    Meter m = {};
    float amp[BANDS];
    float fHi = fminf(9000.0f, fs * 0.45f);
    int lo = max(2, (int)ceilf(50.0f * FFT_N / fs));
    for (int b = 0; b < BANDS; b++) {
      float f = 50.0f * powf(fHi / 50.0f, (b + 1) / (float)BANDS);
      int hi = max(lo + 1, (int)(f * FFT_N / fs));
      hi = min(hi, FFT_N / 2);
      float pk = 0;
      for (int k = lo; k < hi; k++) pk = fmaxf(pk, re[k] * re[k] + im[k] * im[k]);
      float tilt = powf(fmaxf(f, 100.0f) / 1000.0f, 0.3f);   // lift the treble a little
      amp[b] = sqrtf(pk) * 4.0f / FFT_N * tilt;
      lo = min(hi, FFT_N / 2 - 1);
    }

    m.l = levelOf(rmsL);                            // RMS reads far steadier than peak
    m.r = levelOf(rmsR);
    m.lpk = levelOf(pkLc);
    m.rpk = levelOf(pkRc);
    m.corr = (sL > 1e-6f && sR > 1e-6f) ? clamp01((sLR / sqrtf(sL * sR) + 1.0f) * 0.5f) * 2.0f - 1.0f : 0.0f;
    m.clipNow = loL <= 1 || hiL >= 4094 || loR <= 1 || hiR >= 4094;
    // Scope and X-Y: a triggered window, so the trace stands still instead of sliding.
    // The trigger arms when the left channel drops a tenth of its peak below the mean and
    // fires on the next rise back through it, then walks back to the crossing itself.
    int scLen = (int)(fs * scopeMs / 1000.0f);
    scLen = constrain(scLen, 32, SCOPE_MAX);
    float scThr = fmaxf(1.0f, 0.10f * pkLc);
    int trig = 0;
    bool armed = false;
    for (int i = 1; i < FFT_N - scLen; i++) {
      float v = rawL[i] - mL;
      if (!armed) { if (v < -scThr) armed = true; }
      else if (v >= scThr) {
        trig = i;
        while (trig > 0 && rawL[trig] - mL > 0) trig--;
        break;
      }
    }
    m.scopeLen = scLen;
    m.scPkL = m.scPkR = 0;
    for (int k = 0; k < scLen; k++) {
      m.scL[k] = rawL[trig + k];
      m.scR[k] = rawR[trig + k];
      m.scPkL = fmaxf(m.scPkL, fabsf(m.scL[k] - mL));
      m.scPkR = fmaxf(m.scPkR, fabsf(m.scR[k] - mR));
    }
    {                                                // short-term loudness from the 3 s energy ring
      float sumL = 0, sumR = 0;
      for (int k = 0; k < luFilled; k++) { sumL += luHopL[k]; sumR += luHopR[k]; }
      float ms = luFilled ? (sumL + sumR) / (luFilled * 512.0f) : 0;
      m.lufs = ms > 1e-12f ? -0.691f + 10.0f * log10f(ms) : -100.0f;
      if (m.lufs < -70.0f) m.lufs = -100.0f;
    }

    // Bands are drawn in decibels below the strongest one, so quieter bands stay visible
    // instead of collapsing towards zero, and the whole spectrum is scaled by the input level.
    float topAmp = 0;
    for (int b = 0; b < BANDS; b++) topAmp = fmaxf(topAmp, amp[b]);
    float lvl = fmaxf(m.l, m.r);
    m.ampTop = topAmp;
    bool lit = lvl > 0 && topAmp > 0 && countsToMv(topAmp) >= floorMv;
    for (int b = 0; b < BANDS; b++) {
      if (!lit || amp[b] <= 0) { m.band[b] = 0; continue; }
      float rel = 20.0f * log10f(amp[b] / topAmp);   // 0 dB at the strongest band, negative below
      m.band[b] = lvl * clamp01(1.0f + rel / SPEC_DB_RANGE);
    }
    m.dcL = dcL; m.dcR = dcR;
    m.minL = countsToMv(loL) / 1000; m.maxL = countsToMv(hiL) / 1000;
    m.minR = countsToMv(loR) / 1000; m.maxR = countsToMv(hiR) / 1000;
    m.rmsLv = countsToMv(rmsL) / 1000; m.rmsRv = countsToMv(rmsR) / 1000;
    m.signal = countsToMv(rmsL) > gateMv || countsToMv(rmsR) > gateMv;
    lastLvl += (fmaxf(m.l, m.r) - lastLvl) * 0.10f;   // slow enough to ignore a lone burst

    portENTER_CRITICAL(&meterMux);
    specSeq++;                                   // a new spectrum is ready to plot
    shared = m;
    portEXIT_CRITICAL(&meterMux);
#if ADC_DMA
    vTaskDelay(dmaReady ? 1 : 2);                  // DMA reads block, so only a token yield is needed
#else
    vTaskDelay(2);                                 // keep the watchdog happy
#endif
  }
}

// ---------------- Encoder ----------------
volatile int encCount = 0;
volatile uint8_t encPrev = 0;
void IRAM_ATTR encISR() {
  static const DRAM_ATTR int8_t table[16] = {0,1,-1,0, -1,0,0,1, 1,0,0,-1, 0,-1,1,0};
  uint8_t cur = (digitalRead(ENC_A) << 1) | digitalRead(ENC_B);
  encCount += table[(encPrev << 2) | cur];
  encPrev = cur;
}

// ---------------- TDA7440 ----------------
static uint8_t tdaReg[8];
static bool tdaKnown[8] = {false};
uint16_t tdaErrors = 0;

void tdaWrite(uint8_t reg, uint8_t val) {
  if (reg < 8 && tdaKnown[reg] && tdaReg[reg] == val) return;   // nothing changed
  Wire.beginTransmission(TDA_ADDR);
  Wire.write(reg);
  Wire.write(val);
  uint8_t err = Wire.endTransmission();
  if (err) tdaErrors++;
  else if (reg < 8) { tdaReg[reg] = val; tdaKnown[reg] = true; }
}

// -14..0 dB -> 0..7, then +2..+14 dB -> 14..8
uint8_t toneCode(int db) {
  db = constrain(db, -TONE_MAX, TONE_MAX);
  return db <= 0 ? (db + 14) / 2 : 15 - db / 2;
}

void applyAudio() {
  int c = source - 1;
  int v = appliedVol;
  int gainSteps = v > 0 ? (v + 1) / 2 : 0;          // input gain is 2 dB per step
  int atten = v > 0 ? gainSteps * 2 - v : -v;       // volume trims to 1 dB
  int extra = atten > 47 ? atten - 47 : 0;

  int bass = chBass[c], treb = chTreb[c];
  int attL = extra + (balance > 0 ? balance : 0);
  int attR = extra + (balance < 0 ? -balance : 0);

  tdaWrite(0x00, 3 - c);                            // input select (IN1 = 3)
  tdaWrite(0x01, constrain(gainSteps, 0, 15));      // input gain
  tdaWrite(0x02, muted ? 56 : min(atten, 47));      // volume / mute
  tdaWrite(0x03, toneCode(bass));
  tdaWrite(0x05, toneCode(treb));
  tdaWrite(0x06, constrain(attR, 0, 79));           // right attenuator
  tdaWrite(0x07, constrain(attL, 0, 79));           // left attenuator
}

// ---------------- Settings storage ----------------
void loadSettings() {
  prefs.begin("audio-settings", true);              // same keys as the original
  for (int i = 0; i < 4; i++) {
    String n = String(i + 1);
    // the globals are the defaults, so there is one place to change them
    chVol[i]  = constrain(prefs.getInt(("vol" + n).c_str(), chVol[i]), VOL_MIN, VOL_MAX);
    chBass[i] = constrain(prefs.getInt(("bas" + n).c_str(), chBass[i]), -TONE_MAX, TONE_MAX) / 2 * 2;
    chTreb[i] = constrain(prefs.getInt(("tre" + n).c_str(), chTreb[i]), -TONE_MAX, TONE_MAX) / 2 * 2;
  }
  balance  = constrain(prefs.getInt("balance", balance), -BAL_MAX, BAL_MAX);
  source   = constrain(prefs.getInt("input", source), 1, 4);
  view     = prefs.getUChar("view", view) % V_COUNT;      // 5 is the scope: no migration, or it
  if (view != V_CLOCK) meterView = view;              // would be eaten on every reboot
  prefs.end();
}

void saveSettings() {
  pauseDmaForFlash();
  prefs.begin("audio-settings", false);
  for (int i = 0; i < 4; i++) {
    String n = String(i + 1);
    prefs.putInt(("vol" + n).c_str(), chVol[i]);
    prefs.putInt(("bas" + n).c_str(), chBass[i]);
    prefs.putInt(("tre" + n).c_str(), chTreb[i]);
  }
  prefs.putInt("balance", balance);
  prefs.putInt("input", source);
  prefs.putUChar("view", view);
  prefs.end();
  resumeDmaAfterFlash();
}

// ---------------- Display / radio settings ----------------
uint8_t scopeMsSnap(int v) {                         // only the four offered windows exist
  return v <= 3 ? 2 : (v <= 7 ? 5 : (v <= 15 ? 10 : 20));
}

void loadUiPrefs() {
  Preferences p;
  p.begin("ui", false);
  gateMv      = constrain(p.getInt("gatemv", gateMv), 0, 3000);
  fullMv      = constrain(p.getInt("fullmv", fullMv), 50, 3000);
  floorMv     = constrain(p.getInt("floormv", floorMv), 0, 3000);
  attenSel    = 3;                            // fixed: the widest range, which cannot clip
  oversample  = constrain(p.getInt("os", oversample), 1, 8);
#if ADC_DMA
  samplerReq  = p.getBool("dma", true) ? 1 : 0;    // DMA by default; saved as false after a fallback
#else
  samplerReq  = 0;                                 // DMA is disabled: ignore any saved flag
#endif
  ballistics  = p.getUChar("ball", 0) ? 1 : 0;
  scopeMs     = scopeMsSnap(p.getUChar("scope", scopeMs));
  radioOn     = p.getBool("radio", true);
  dimBright   = constrain(p.getInt("dim", dimBright), 5, 255);
  volMax      = constrain(p.getInt("vmax", volMax), VOL_MIN, VOL_MAX);
  clampVolume();
  panelInvert  = p.getBool("inv", panelInvert) ? 1 : 0;
  panelBgr     = p.getBool("bgr", panelBgr) ? 1 : 0;
  panelRot     = p.getUChar("rot", panelRot) == 3 ? 3 : 1;
  panelInitSel = p.getBool("init", panelInitSel) ? 1 : 0;
  wxLat        = p.getFloat("wlat", wxLat);
  wxLon        = p.getFloat("wlon", wxLon);
  wxUnit       = p.getBool("wxf", wxUnit == 1) ? 1 : 0;
  radioHoldMs  = (uint32_t)constrain(p.getInt("hold", (int)(radioHoldMs / 60000)), 1, 180) * 60000UL;
  String tz = p.getString("tz", tzStr);
  if (tz.length() && tz.length() < sizeof(tzStr)) tz.toCharArray(tzStr, sizeof(tzStr));
  p.end();
  if (fullMv < gateMv + 50) fullMv = gateMv + 50;
}

void saveUiPrefs() {
  pauseDmaForFlash();
  Preferences p;
  p.begin("ui", false);
  p.putInt("gatemv", gateMv);
  p.putInt("fullmv", fullMv);
  p.putInt("floormv", floorMv);
  p.putInt("os", oversample);
  p.putBool("dma", ADC_DMA && samplerReq == 1);
  p.putUChar("ball", ballistics);
  p.putUChar("scope", scopeMs);
  p.putBool("radio", radioOn);
  p.putInt("dim", dimBright);
  p.putInt("vmax", volMax);
  p.putBool("inv", panelInvert);
  p.putBool("bgr", panelBgr);
  p.putUChar("rot", panelRot);
  p.putBool("init", panelInitSel);
  p.putString("tz", tzStr);
  p.putFloat("wlat", wxLat);
  p.putFloat("wlon", wxLon);
  p.putBool("wxf", wxUnit == 1);
  p.putInt("hold", (int)(radioHoldMs / 60000));
  p.end();
  resumeDmaAfterFlash();
}

void wifiOn() {                                      // SRC held: bring the radio up, no reboot
#if DEBUG_WIFI
  if (wifiState) return;                             // already up, nothing to do
  radioOn = true;
  saveUiPrefs();
  wifiBegin();
  Serial.println("wifi on (SRC held)");
#endif
}

// ---------------- Drawing helpers ----------------
void smallText(const char *s, int x, int y, uint16_t c) {
  g.setFont(); g.setTextColor(c); g.setCursor(x, y); g.print(s);
}

int textWidth(const char *s, const GFXfont *f) {
  int16_t x, y; uint16_t w, h;
  g.setFont(f); g.getTextBounds(s, 0, 60, &x, &y, &w, &h);
  return x + w;
}

void bigText(const char *s, const GFXfont *f, int x, int baseline, uint16_t c) {
  g.setFont(f); g.setTextColor(c); g.setCursor(x, baseline); g.print(s);
}

// Centre on the ink, not on the cursor, so letters and digits both sit true.
void centerText(const char *s, const GFXfont *f, int baseline, uint16_t c) {
  int16_t x1, y1; uint16_t w, h;
  g.setFont(f); g.getTextBounds(s, 0, baseline, &x1, &y1, &w, &h);
  g.setTextColor(c); g.setCursor((SCR_W - (int)w) / 2 - x1, baseline); g.print(s);
}

void rightText(const char *s, const GFXfont *f, int xRight, int baseline, uint16_t c) {
  int16_t x1, y1; uint16_t w, h;
  g.setFont(f); g.getTextBounds(s, 0, baseline, &x1, &y1, &w, &h);
  g.setTextColor(c); g.setCursor(xRight - x1 - (int)w, baseline); g.print(s);
}

uint16_t levelColor(float pos) {
  return pos > 0.90f ? C_RED : (pos > 0.72f ? C_AMBER : C_GREEN);
}

// Input number pill: 3 px padding, the 6 px default-font cells, 3 px padding.
int pillWidth(const char *s) { return 6 * (int)strlen(s) + 6; }

uint16_t inputColor(uint8_t in) {                    // a colour per input, worn by its pill
  static const uint16_t c[4] = {C_TEAL, C_VIOLET, C_AMBER, C_BLUE};
  return c[(in - 1) & 3];
}

void pill(const char *s, int x, int y, uint16_t bg, uint16_t fg) {
  g.fillRoundRect(x, y, pillWidth(s), 10, 3, bg);
  smallText(s, x + 3, y + 1, fg);
}

// One WiFi indicator for every screen. The clock adds the signal level; the music
// screens only need to say whether the radio is up, so they share this label.
const char *wifiLabel(uint16_t &c) {
  if (wifiState >= 2) { c = C_TEAL;  return "WIFI"; }
  if (!radioOn)       { c = C_MUTED; return "WIFI OFF"; }
  c = C_TRACK;        return "WIFI";                 // armed, asleep between sync windows
}

void wifiTagAt(int x, int y) {                       // dark backing: readable over any screen
  uint16_t c;
  const char *s = wifiLabel(c);
  int w = 6 * (int)strlen(s);
  g.fillRect(x - 1, y - 1, w + 2, 9, C_BG);
  smallText(s, x, y, c);
}

void wifiTagRight(int xRight, int y) {
  uint16_t c;
  const char *s = wifiLabel(c);
  wifiTagAt(xRight - 6 * (int)strlen(s) + 1, y);
}

void statusBar() {
  char s[12];
  snprintf(s, sizeof(s), "IN%d", source);
  pill(s, 0, 0, inputColor(source), C_BG);
  wifiTagAt(30, 1);
}

// The volume, on every screen: a small badge in the top-right corner, dark enough
// to read over the cream VU faces and quiet enough not to fight the content.
void volumeTag() {
  char s[12];
  if (muted) snprintf(s, sizeof(s), "MUTE");
  else snprintf(s, sizeof(s), "%+d dB", chVol[source - 1]);
  int w = 6 * (int)strlen(s) + 6;
  g.fillRoundRect(SCR_W - w, 0, w, 10, 3, C_FRAME);
  smallText(s, SCR_W - w + 3, 1, muted ? C_RED : C_TEXT);
}

// ---------------- Idle meters ----------------
float uiBand[BANDS], uiPeak[BANDS], uiL, uiR, pkL, pkR;
uint8_t hold[BANDS], holdL, holdR;
bool clipLamp = false;

// Meter ballistics. VU rises and falls to 99% in 300 ms (time constant ~65 ms).
// PPM rises in about 10 ms and falls 20 dB in 1.7 s. Both use the RMS level, so a steady
// tone reads the same in VU and PPM and PPM only shows fast starts and slow tails.
// Peaks always hold for 20 frames, then sink slowly.
void fall(float &shown, float target, float &peak, uint8_t &h, float dt) {
  if (ballistics == 0) {
    shown += (target - shown) * fminf(1.0f, dt / 0.065f);   // 300 ms to 99%
  } else if (target > shown) {
    shown += (target - shown) * fminf(1.0f, dt / 0.010f);
  } else {
    float span = 20.0f * log10f((float)fullMv / fmaxf(1.0f, (float)gateMv));
    shown = fmaxf(target, shown - dt * (20.0f / 1.7f) / fmaxf(1.0f, span));
  }
  if (shown >= peak) { peak = shown; h = 20; }
  else if (h) h--;
  else peak = fmaxf(0.0f, peak - 0.7f * dt);
}

void segBar(int x, int y, int n, int pitch, int w, int hgt, float val, float peak) {
  float f = val * n;
  int lit = (int)f, p = (int)(peak * n + 0.5f) - 1;
  for (int i = 0; i < n; i++) {
    float pos = (i + 1) / (float)n;
    uint16_t c = i < lit ? levelColor(pos) : C_TRACK;
    if (i == p && p >= 0) c = C_TEXT;
    g.fillRect(x + i * pitch, y, w, hgt, c);
  }
  if (lit < n) {                                   // partially lit segment: smooth edge
    int pw = (int)((f - lit) * (pitch - 1) + 0.5f);
    if (pw > 0) g.fillRect(x + lit * pitch, y, pw, hgt, levelColor((lit + 1) / (float)n));
  }
}

#define SEG_N  15                                   // spectrum segments (3 px pitch)
#define BAND_P 11                                   // 14 bands over 160 px
#define BAND_W  9
#define SPEC_BASE 56                                // bottom row of the spectrum bars
#define SPEC_TOP  (SPEC_BASE - (SEG_N - 1) * 3)     // top row of the tallest segment
void drawSpectrum() {
  for (int b = 0; b < BANDS; b++) {
    int x = (SCR_W - (BANDS - 1) * BAND_P - BAND_W) / 2 + b * BAND_P;
    int lit = (int)(uiBand[b] * SEG_N + 0.5f);
    for (int s = 0; s < SEG_N; s++) {
      int y = SPEC_BASE - s * 3;
      if (s < lit)     g.fillRect(x, y, BAND_W, 2, levelColor((s + 1) / (float)SEG_N));
      else if (s == 0) g.fillRect(x, y, BAND_W, 2, C_TRACK);
    }
    if (uiPeak[b] > 0.05f) {                        // peak mark rides the segment tops
      int py = SPEC_BASE + 3 - (int)(uiPeak[b] * SEG_N * 3);
      g.drawFastHLine(x, py < SPEC_TOP ? SPEC_TOP : py, BAND_W, C_TEXT);
    }
  }
  smallText("L", 2, 61, C_MUTED);
  smallText("R", 2, 70, C_MUTED);
  segBar(12, 62, 21, 7, 6, 6, uiL, pkL);
  segBar(12, 71, 21, 7, 6, 6, uiR, pkR);
}

void drawBars() {
  smallText("L", 3, 18, C_TEXT);
  smallText("R", 3, 46, C_TEXT);
  segBar(13, 12, 20, 7, 6, 24, uiL, pkL);
  segBar(13, 40, 20, 7, 6, 24, uiR, pkR);
  const char *lab[4] = {"-26", "-16", "-6", "0"};
  const int   pos[4] = {13, 58, 104, 145};
  for (int i = 0; i < 4; i++) smallText(lab[i], pos[i], 68, C_MUTED);
}

void needle(int ch, int x0, float v, float pk, const char *name) {
  const int y0 = 11, w = 76, h = 66;                 // 76x66 dial in a dark case
  const int cx = x0 + 38, cy = y0 + 52, r = 46;      // pivot high, so the arc fills the face
  const int SW = 48;                                 // degrees either side of vertical
  g.fillRoundRect(x0 - 2, y0 - 2, w + 4, h + 4, 6, C_FRAME);
  g.fillRoundRect(x0, y0, w, h, 5, C_CREAM);                          // cream dial face
  g.drawRoundRect(x0, y0, w, h, 5, C_CREAM_D);
  static uint32_t litAt[2] = {0, 0};                                        // the LED holds a peak
  if (pk > PEAK_LED_LEVEL || v > 0.90f) litAt[ch] = millis();
  bool lit = (millis() - litAt[ch] < 400) && ((millis() / 120) & 1);      // then flashes
  if (lit) g.fillCircle(x0 + 68, y0 + 7, 5, COL(64,16,18));           // glow around it
  g.fillCircle(x0 + 68, y0 + 7, 3, lit ? C_RED : COL(96,34,36));      // peak LED
  g.fillCircle(x0 + 68, y0 + 7, 1, lit ? COL(250,214,210) : C_CREAM_D);

  for (int d = -SW; d <= SW; d += 4) {                                // scale arc and ticks
    float a = d * DEG_TO_RAD, sn = sinf(a), cs = cosf(a);
    bool major = ((d + SW) % 16) < 4;
    int r2 = r - (major ? 5 : 2);
    g.drawLine(cx + sn * r2, cy - cs * r2, cx + sn * r, cy - cs * r, C_FRAME);
    if (d >= 26)                                                      // red zone at the loud end
      g.drawLine(cx + sn * (r + 1), cy - cs * (r + 1),
                 cx + sn * (r + 3), cy - cs * (r + 3), C_RED);
  }
  static const int lab[2] = {-44, 44};
  static const char *txt[2] = {"20", "0"};
  for (int i = 0; i < 2; i++) {
    float a = lab[i] * DEG_TO_RAD;
    int rr = r - 13;
    smallText(txt[i], cx + (int)(sinf(a) * rr) - 3, cy - (int)(cosf(a) * rr) - 3, C_FRAME);
  }
  float pa = (-SW + 2 * SW * pk) * DEG_TO_RAD;                        // peak mark on the arc
  g.drawLine(cx + sinf(pa) * (r - 3), cy - cosf(pa) * (r - 3),
             cx + sinf(pa) * r, cy - cosf(pa) * r, C_RED);
  const int bx = x0 + 44, by = y0 + 54;                               // LED strip, bottom right
  for (int i = 0; i < 6; i++)
    g.fillRect(bx + i * 4, by, 3, 6, v * 6 > i ? levelColor((i + 1) / 6.0f) : C_CREAM_D);
  bigText(name, &FreeSansBold9pt7b, x0 + 5, y0 + 64, C_FRAME);
  float a = (-SW + 2 * SW * v) * DEG_TO_RAD, sn = sinf(a), cs = cosf(a);  // needle
  g.drawLine(cx, cy, cx + sn * (r - 2), cy - cs * (r - 2), C_FRAME);
  g.drawLine(cx + 1, cy, cx + sn * (r - 2) + 1, cy - cs * (r - 2), C_FRAME);
  g.fillCircle(cx, cy, 2, C_FRAME);
}

float ndlL, ndlR, npkL, npkR;
void drawNeedles() {
  needle(0, 2, ndlL, npkL, "L");
  needle(1, 82, ndlR, npkR, "R");
}

// Scope: the raw L and R window, DC removed, as two traces over 160 px.
// The window's own mean, not the mean of the whole FFT window: with a short window the two
// differ, and the trace would sit off its lane's centre line.
float scopeMean(const uint16_t *w, int len) {
  float s = 0;
  for (int i = 0; i < len; i++) s += w[i];
  return s / len;
}

// Two lanes, each triggered and auto-gained, so the trace stands still and fills its lane
// whatever the input level is. Column min/max keeps a wide window from aliasing into jaggies.
void drawScope(Meter &m) {
  const int GX = 9;                                  // gutter for the channel letters
  const int laneTop[2] = {14, 42};
  const int laneH = 24, half = 11;
  static float gain[2] = {0, 0};
  const int len = constrain((int)m.scopeLen, 1, SCOPE_MAX);
  for (int x = GX; x < SCR_W; x += 38) g.drawFastVLine(x, laneTop[0], laneH * 2 + 4, C_TRACK);
  for (int ch = 0; ch < 2; ch++) {
    const int cy = laneTop[ch] + laneH / 2;
    g.drawFastHLine(GX, cy, SCR_W - GX, C_TRACK);
    const uint16_t *w = ch ? m.scR : m.scL;
    const float dc = scopeMean(w, len);
    const float pk = ch ? m.scPkR : m.scPkL;
    float target = fminf(half / fmaxf(pk, 4.0f), 0.060f);   // px per count, never into silence
    gain[ch] = gain[ch] ? gain[ch] + (target - gain[ch]) * 0.25f : target;
    const uint16_t c = ch ? C_AMBER : C_TEAL;
    if (len >= SCR_W - GX) {                         // more samples than columns: min/max
      for (int x = GX; x < SCR_W; x++) {
        int i0 = (x - GX) * (len - 1) / (SCR_W - GX - 1);
        int i1 = (x - GX + 1) * (len - 1) / (SCR_W - GX - 1);
        if (i1 <= i0) i1 = i0 + 1;
        float hi = 0, lo = 0;
        for (int i = i0; i < i1 && i < len; i++) {
          float v = (w[i] - dc) * gain[ch];
          if (v > hi) hi = v;
          if (v < lo) lo = v;
        }
        int y0 = constrain(cy - (int)hi, cy - half, cy + half);
        int y1 = constrain(cy - (int)lo, cy - half, cy + half);
        g.drawFastVLine(x, y0, y1 - y0 + 1, c);
      }
    } else {                                         // fewer: join the samples up
      int px = GX, py = cy;
      for (int x = GX; x < SCR_W; x++) {
        float p = (float)(x - GX) * (len - 1) / (SCR_W - GX - 1);
        int i = (int)p;
        float f = p - i, a = w[i] - dc, b = w[min(i + 1, len - 1)] - dc;
        int y = constrain(cy - (int)((a + (b - a) * f) * gain[ch]), cy - half, cy + half);
        if (x > GX) g.drawLine(px, py, x, y, c);
        px = x; py = y;
      }
    }
    smallText(ch ? "R" : "L", 2, cy - 3, c);
  }
  char t[12];
  snprintf(t, sizeof(t), "%d ms", scopeMs);
  smallText(t, 2, SCR_H - 9, C_MUTED);
  smallText("auto", SCR_W - 26, SCR_H - 9, C_MUTED);
}

// X-Y Lissajous in a square box, with the phase correlation beside it. The box is
// auto-gained like the scope, so a quiet record still fills it.
void drawXY(Meter &m) {
  const int bx = 4, by = 11, bw = 62, bh = 62;
  g.drawRect(bx, by, bw, bh, C_TRACK);
  g.drawFastVLine(bx + bw / 2, by + 1, bh - 2, C_TRACK);
  g.drawFastHLine(bx + 1, by + bh / 2, bw - 2, C_TRACK);
  static float gxy = 0;
  float pk = fmaxf(m.scPkL, m.scPkR);
  float target = fminf((bw * 0.46f) / fmaxf(pk, 4.0f), 0.120f);
  gxy = gxy ? gxy + (target - gxy) * 0.25f : target;
  const int len = constrain((int)m.scopeLen, 1, SCOPE_MAX);
  const float dcL = scopeMean(m.scL, len), dcR = scopeMean(m.scR, len);
  int px = 0, py = 0;
  for (int k = 0; k < len; k++) {
    int x = bx + bw / 2 + (int)((m.scL[k] - dcL) * gxy);
    int y = by + bh / 2 - (int)((m.scR[k] - dcR) * gxy);
    x = constrain(x, bx + 1, bx + bw - 2);
    y = constrain(y, by + 1, by + bh - 2);
    if (k) g.drawLine(px, py, x, y, k > len - 24 ? C_WHITE : C_TEAL);
    px = x; py = y;
  }
  int rx = bx + bw + 8;
  smallText("PHASE", rx, 13, C_MUTED);
  char v[12];
  snprintf(v, sizeof(v), "%+.2f", m.corr);
  bigText(v, &FreeSansBold9pt7b, rx, 34, m.corr < -0.1f ? C_ORANGE : (m.corr > 0.1f ? C_TEAL : C_TEXT));
  const int bwid = SCR_W - rx - 4;
  g.fillRect(rx, 39, bwid, 5, C_TRACK);
  int c0 = rx + bwid / 2, c1 = rx + (int)((m.corr + 1.0f) * 0.5f * (bwid - 1));
  g.fillRect(min(c0, c1), 39, abs(c1 - c0) + 1, 5, C_TEAL);
  g.drawFastVLine(c0, 38, 7, C_TEXT);
  smallText("LUFS", rx, 53, C_MUTED);
  if (m.lufs > -70.0f) snprintf(v, sizeof(v), "%+.1f", m.lufs);
  else snprintf(v, sizeof(v), "--");
  bigText(v, &FreeSansBold9pt7b, rx, 72, m.lufs > -70.0f ? C_TEXT : C_MUTED);
}

// ---------------- Plasma: a Milkdrop-flavoured field ----------------
// Four sine ridges over a radial ramp, all through byte LUTs so a 12800-pixel
// field costs LUT reads rather than maths. Bass drives the wave speeds, treble
// the palette rotation, level the ridge depth and the brightness.
#define PAL_N 64
uint16_t pal[PAL_N];
uint8_t sinT[256];
float pb1 = 0, pb2 = 0, pb3 = 0, pb4 = 0, pHue = 0;

uint16_t lerp565(uint16_t a, uint16_t b, uint8_t f) {
  int ar = (a >> 11) & 0x1F, ag = (a >> 5) & 0x3F, ab = a & 0x1F;
  int br = (b >> 11) & 0x1F, bg = (b >> 5) & 0x3F, bb = b & 0x1F;
  return (uint16_t)((((ar + (((br - ar) * f) >> 8)) & 0x1F) << 11) |
                    (((ag + (((bg - ag) * f) >> 8)) & 0x3F) << 5) |
                     ((ab + (((bb - ab) * f) >> 8)) & 0x1F));
}

uint16_t dim565(uint16_t c, uint8_t k) {
  int r = ((c >> 11) & 0x1F) * k >> 8, g = ((c >> 5) & 0x3F) * k >> 8, b = (c & 0x1F) * k >> 8;
  return (uint16_t)((r << 11) | (g << 5) | b);
}
// eight anchors: a full hue wheel, so neighbouring bands differ instead of smearing
static const uint16_t paletteAnchor[8] = {C_TEAL, C_BLUE, C_VIOLET, C_PINK,
                                          C_RED, C_ORANGE, C_AMBER, C_LIME};
uint8_t palGain[PAL_N];

uint16_t rawPalEntry(int i) {
  int seg = i * 8 / PAL_N;
  int f = (i * 8 * 256 / PAL_N) & 255;
  return lerp565(paletteAnchor[seg], paletteAnchor[(seg + 1) % 8], (uint8_t)f);
}

uint16_t lumaOf(uint16_t c) {
  return (uint16_t)(2 * ((c >> 11) & 0x1F) + 4 * ((c >> 5) & 0x3F) + (c & 0x1F));
}

void initPalette() {                  // even the hue wheel out, but only halfway: full
  int lo = 4096;                      // flattening dims every bright anchor to the dimmest
  for (int i = 0; i < PAL_N; i++) { int L = lumaOf(rawPalEntry(i)); if (L < lo) lo = L; }
  for (int i = 0; i < PAL_N; i++) {
    int L = lumaOf(rawPalEntry(i));
    int full = (L > 0 ? min(255, 255 * lo / L) : 255);
    palGain[i] = (uint8_t)((255 + full) / 2);
  }
}

void palette(float lvl, float tre) {                 // rebuilt each frame: 64 lerps is nothing
  int k = 205 + (int)(50 * lvl) + (int)(20 * tre);
  if (k > 255) k = 255;
  for (int i = 0; i < PAL_N; i++)
    pal[i] = dim565(rawPalEntry(i), (uint8_t)((k * palGain[i]) >> 8));
}

// A tetromino drifting down behind the bars, so the field behind them is alive
// even when the music is only in the low bands.
void blockDrop(float dt) {
  static const uint8_t shapes[7][4] = {
    {0x0F, 0x00, 0x00, 0x00}, {0x03, 0x03, 0x00, 0x00}, {0x07, 0x01, 0x00, 0x00},
    {0x07, 0x04, 0x00, 0x00}, {0x03, 0x06, 0x00, 0x00}, {0x06, 0x03, 0x00, 0x00},
    {0x02, 0x07, 0x00, 0x00},
  };
  static int8_t shape = -1;
  static int px = 0;
  static float py = 12, wait = 1.5f;
  static uint16_t col = C_TEAL;
  if (shape < 0) {                                    // wait, then drop a new piece
    wait -= dt;
    if (wait > 0) return;
    shape = (int8_t)(esp_random() % 7);
    px = 4 + (int)(esp_random() % (SCR_W - 34));
    py = 12;                                        // below the status bar, clear of the pill
    col = pal[(int)(esp_random() % PAL_N)];
  }
  py += dt * 9.0f;
  for (int pass = 0; pass < 2; pass++)               // a dark gap round the piece first, so it
    for (int r = 0; r < 4; r++)                      // reads as one solid object in front of
      for (int c = 0; c < 4; c++)                    // the block wall rather than part of it
        if (shapes[shape][r] & (1 << (3 - c))) {
          int bx = px + c * 7, by = (int)py + r * 7;
          if (!pass) { g.fillRect(bx - 1, by - 1, 8, 8, C_BG); continue; }
          g.fillRect(bx, by, 6, 6, dim565(col, 215));           // the block
          g.fillRect(bx, by, 6, 1, dim565(col, 255));           // lit top edge
          g.fillRect(bx, by, 1, 6, dim565(col, 245));           // lit left edge
          g.fillRect(bx + 5, by + 1, 1, 5, dim565(col, 150));   // shaded right edge
        }
  if (py > SCR_H) { shape = -1; wait = 1.5f + (esp_random() % 40) * 0.1f; }
}

void drawBlocks(float dt) {               // chunky equaliser: the segment style the board
  static float ph = 0;                   // tolerates, in the plasma's palette
  static float hue = 0;
  static float pk[32] = {0};
  static bool ready = false;
  if (!ready) {                          // the sine table and the palette are one-time costs
    for (int i = 0; i < 256; i++) sinT[i] = (uint8_t)(128 + 127 * sinf(i * 6.2831853f / 256));
    initPalette();
    ready = true;
  }
  float bass = (uiBand[0] + uiBand[1] + uiBand[2]) / 3.0f;
  float mid  = (uiBand[5] + uiBand[6] + uiBand[7]) / 3.0f;
  float tre  = (uiBand[11] + uiBand[12] + uiBand[13]) / 3.0f;
  float lvl  = fmaxf(uiL, uiR);
  hue += dt * (5 + 18 * tre);
  ph += dt * (6 + 22 * mid);
  palette(lvl, tre);

  // Discrete blocks, not a solid bar: 7x6 cells on a 8x7 pitch, so the equaliser reads as
  // stacked bricks with a gap round each one, in the same grid the tetrominoes fall through.
  const int cols = 20, pitchX = SCR_W / cols, pitchY = 7;
  const int bw = pitchX - 1, bh = pitchY - 1, base = SCR_H - 6, full = 62;
  for (int i = 0; i < cols; i++) {
    int b = i * BANDS / cols;
    int h = (int)(full * powf(uiBand[b], 0.7f));              // bands arrive as 0..1
    int idle = 3 + sinT[(int)(ph * 2 + i * 21) & 255] / 64;   // never quite still when quiet
    if (h < idle) h = idle;
    if (uiBand[b] > pk[i]) pk[i] = uiBand[b];
    else pk[i] = fmaxf(0.0f, pk[i] - 0.7f * dt);              // peaks sink slower than the bars
    int x = i * pitchX + 1;
    for (int y = 0; y < h; y += pitchY) {
      uint16_t c = pal[(i * 2 + y / 2 + (int)hue) & (PAL_N - 1)];  // hue sweeps across, and up
      g.fillRect(x, base - y - bh, bw, bh, c);
    }
    int kp = (int)(pk[i] * full) / pitchY;                    // peak cap, snapped to the grid
    if (kp * pitchY > h) g.fillRect(x, base - kp * pitchY - bh, bw, 2, C_WHITE);
  }
  blockDrop(dt);                                    // in front of the bars, as solid blocks
  char in[8];
  snprintf(in, sizeof(in), "IN%d", source);
  pill(in, 0, 0, inputColor(source), C_BG);
}

// Spectrogram, drawn as a receding terrain: each slice is the spectrum at one
// moment, older slices sit further away, higher up and flatter, so the music
// stacks up as ridges you can read across. Colour carries level - blue through
// teal and green to amber, red and white - dimmed with distance.
const int WF_SLICES = 18;

uint16_t heatColour(float v, float depth) {
  uint16_t c;
  if (v > 0.82f)      c = C_WHITE;
  else if (v > 0.62f) c = C_RED;
  else if (v > 0.44f) c = C_AMBER;
  else if (v > 0.26f) c = C_GREEN;
  else if (v > 0.12f) c = C_TEAL;
  else                c = C_BLUE;
  return dim565(c, (uint8_t)(255 - (int)(175 * depth)));   // the far end fades harder
}

void drawWaterfall(float dt) {
  static float hist[WF_SLICES][BANDS];     // newest slice first
  static uint32_t plotted = 0;
  static bool ready = false;
  if (!ready) {
    initPalette();
    memset(hist, 0, sizeof(hist));
    plotted = specSeq;
    ready = true;
  }
  if (specSeq != plotted) {                // one slice per published spectrum
    plotted = specSeq;
    memmove(&hist[1][0], &hist[0][0], sizeof(hist) - sizeof(hist[0]));
    for (int b = 0; b < BANDS; b++) hist[0][b] = uiBand[b];
  }
  uint16_t *buf = g.getBuffer();
  if (!buf) return;

  // A valley running away from you: the near slice is wider than the glass and sits
  // at the bottom edge, and every slice behind it narrows and climbs toward a
  // vanishing point at the top centre, so both edges converge inside the panel.
  const int horizon = 17, floorY = SCR_H - 3, frontW = 212;
  for (int k = WF_SLICES - 1; k >= 0; k--) {          // oldest first, newest over the top
    float t = k / (float)(WF_SLICES - 1);
    float sc = 1.0f - 0.84f * t;                      // 1.00 at the front, 0.16 at the horizon
    int w = (int)(frontW * sc);
    int y = floorY - (int)((floorY - horizon) * t);
    int x0 = (SCR_W - w) / 2;
    if (t < 0.7f) g.fillRect(x0, y, w, 1, C_TRACK);    // the slice's own ground line
    int bw = max(2, (int)(w / (float)BANDS) + 1);
    for (int b = 0; b < BANDS; b++) {
      float v = hist[k][b];
      if (v < 0.03f) continue;
      float nl = b ? hist[k][b - 1] : 0, nr = b + 1 < BANDS ? hist[k][b + 1] : 0;
      if (v < 0.16f && nl < 0.05f && nr < 0.05f) continue;   // an isolated sliver is a scratch
      int h = (int)(v * 56 * sc);
      if (h < 2) continue;                            // a 1 px bar reads as a scratch
      g.fillRect(x0 + (int)(b * (w / (float)BANDS)), y - h, bw, h, heatColour(v, t * 1.15f));
    }
  }
  char in[8];
  snprintf(in, sizeof(in), "IN%d", source);
  pill(in, 0, 0, inputColor(source), C_BG);
}

// ---------------- Weather ----------------
// Open-Meteo needs no key: one GET at each radio wake is enough for the next six
// hours. 0,0 means weather is off, and nothing is fetched.
struct WxHour { int8_t temp; uint8_t code; uint8_t pop; };
WxHour wxHour[6];
uint8_t wxCount = 0;
uint32_t wxAt = 0;
bool wxPending = false;               // a fetch is wanted once the clock has a real hour
uint32_t wxTryAt = 0;

static int takeNumbers(const String &s, const char *key, int skip, int n, int16_t *out) {
  int i = s.indexOf(key);
  if (i < 0) return 0;
  i = s.indexOf('[', i);
  if (i < 0) return 0;
  i++;
  int idx = 0, got = 0;
  while (idx < skip + n && i < (int)s.length()) {
    while (i < (int)s.length() && (s[i] == ' ' || s[i] == ',')) i++;
    if (i >= (int)s.length() || s[i] == ']') break;
    int j = i;
    while (j < (int)s.length() && s[j] != ',' && s[j] != ']') j++;
    if (idx >= skip) out[got++] = (int16_t)constrain((int)lroundf(s.substring(i, j).toFloat()), -100, 1000);
    idx++;
    i = j;
  }
  return got;
}

bool fetchWeather() {
  if (wxLat == 0 && wxLon == 0) return false;
  // The API returns whole local days and the hours are picked by the wall clock, so
  // before the time syncs every entry would be read as midnight.
  if (time(nullptr) < 1700000000) return false;
  char url[220];
  snprintf(url, sizeof(url),
           "http://api.open-meteo.com/v1/forecast?latitude=%.4f&longitude=%.4f"
           "&hourly=temperature_2m,weather_code,precipitation_probability"
           "&current=is_day&forecast_days=2&timezone=auto", wxLat, wxLon);
  HTTPClient http;
  http.setTimeout(9000);
  if (!http.begin(url)) return false;
  int rc = http.GET();
  if (rc != 200) { http.end(); return false; }
  String body = http.getString();
  http.end();

  time_t t = time(nullptr);
  struct tm tm;
  localtime_r(&t, &tm);
  int start = constrain(tm.tm_hour, 0, 40);           // the API returns whole local days
  int16_t tt[6] = {0}, cc[6] = {0}, pp[6] = {0};
  if (takeNumbers(body, "\"temperature_2m\":[", start, 6, tt) < 6) return false;
  takeNumbers(body, "\"weather_code\":[", start, 6, cc);
  takeNumbers(body, "\"precipitation_probability\":[", start, 6, pp);
  for (int i = 0; i < 6; i++) {
    wxHour[i].temp = constrain(tt[i], -60, 60);
    wxHour[i].code = constrain(cc[i], 0, 99);
    wxHour[i].pop  = constrain(pp[i], 0, 100);
  }
  int cur = body.indexOf("\"current\":{");              // current_units also has an is_day key
  int d = cur >= 0 ? body.indexOf("\"is_day\":", cur) : -1;
  wxDay = (d >= 0 && d + 9 < (int)body.length() && body[d + 9] == '1') ? 1 : 0;
  wxCount = 6;
  wxAt = millis();
  Serial.printf("weather: %d..%d C, code %d\n", tt[0], tt[5], cc[0]);
  return true;
}

// One current-weather glyph, drawn at any scale, drifting slowly across a dim
// animated backdrop: the weather itself rather than a table of it.
void wxSunAt(int cx, int cy, float k, float ph) {
  int r = (int)(3.4f * k);
  g.fillCircle(cx, cy, r + 1, dim565(C_AMBER, 60));           // a soft halo
  g.fillCircle(cx, cy, r, C_AMBER);
  g.fillCircle(cx - (int)(k), cy - (int)(k), max(1, (int)(r * 0.45f)),
               dim565(C_WHITE, 190));                         // lit side
  for (int i = 0; i < 8; i++) {                               // rays turn, alternate length
    float a = ph * 0.35f + i * 0.785f, sn = sinf(a), cs = cosf(a);
    int r1 = r + 2, r2 = r + 2 + (int)((i & 1 ? 3.4f : 2.2f) * k);
    g.drawLine(cx + sn * r1, cy + cs * r1, cx + sn * r2, cy + cs * r2, C_AMBER);
  }
}

void wxCloudAt(int cx, int cy, float k, uint16_t c) {
  int w = (int)(19 * k), h = (int)(5.5f * k);
  int x = cx - w / 2, y = cy + (int)(1.5f * k);
  g.fillCircle(x + (int)(w * 0.30f), y - (int)(1.6f * k), (int)(4.2f * k), c);   // left bump
  g.fillCircle(x + (int)(w * 0.70f), y - (int)(1.3f * k), (int)(3.2f * k), c);   // right bump
  g.fillRoundRect(x, y - (int)(1.0f * k), w, (int)(4.6f * k), (int)(2.2f * k), c);  // flat base
  g.fillCircle(x + (int)(w * 0.52f), y - (int)(3.0f * k), (int)(1.5f * k), C_BG);   // the notch
}

void wxRainAt(int cx, int cy, float k, float ph, uint16_t c) {
  wxCloudAt(cx, cy - (int)(2 * k), k, C_MUTED);
  for (int i = 0; i < 4; i++) {                               // four drops, slanted, uneven
    int dx = (int)((-5.4f + i * 3.6f) * k);
    int dy = (int)((2 + ((int)(ph * 14) + i * 2) % 5) * k);
    int len = (int)(2.2f * k) + (i & 1);
    g.drawLine(cx + dx, cy + dy, cx + dx - (int)(1.2f * k), cy + dy + len, c);
  }
}

void wxSnowAt(int cx, int cy, float k, float ph, uint16_t c) {
  wxCloudAt(cx, cy - (int)(2 * k), k, C_MUTED);
  for (int i = 0; i < 4; i++) {                               // flakes are little crosses
    int dy = (int)((2 + ((int)(ph * 5) + i * 2) % 6) * k);
    int dx = (int)((-5.4f + i * 3.6f) * k) + (int)(sinf(ph * 1.7f + i) * 1.4f * k);
    int x = cx + dx, y = cy + dy;
    g.fillRect(x - 1, y, 3, 1, c);
    g.fillRect(x, y - 1, 1, 3, c);
  }
}

void wxMoonAt(int cx, int cy, float k, uint16_t c) {
  int r = (int)(6 * k);
  g.fillCircle(cx, cy, r, c);                        // the disc, then the shadow that makes
  g.fillCircle(cx + (int)(3.6f * k), cy - (int)(2.4f * k), (int)(5.2f * k), C_BG);
  if (k >= 1.3f) {                                   // a crescent, with a hint of mare
    g.fillRect(cx - (int)(2.6f * k), cy + (int)(1.8f * k), max(1, (int)(1.6f * k)),
               max(1, (int)(1.2f * k)), dim565(c, 150));
    g.fillRect(cx - (int)(4.0f * k), cy - (int)(0.4f * k), max(1, (int)k),
               max(1, (int)k), dim565(c, 170));
  }
}

void wxGlyphAt(int cx, int cy, float k, uint8_t code, float ph) {
  cy += (int)(sinf(ph * 1.6f) * k);                   // a slow bob, so nothing is frozen
  if (!wxDay) {                                   // after dark the sun is not the icon
    if (code <= 1) { wxMoonAt(cx, cy, k, dim565(C_WHITE, 210)); return; }
    if (code == 2) { wxMoonAt(cx - (int)(4 * k), cy - (int)(3 * k), k * 0.7f,
                             dim565(C_WHITE, 200));
                     wxCloudAt(cx + (int)(3 * k), cy + (int)(2 * k), k, C_MUTED); return; }
  }
  if (code == 0) { wxSunAt(cx, cy, k, ph); return; }
  if (code <= 2) { wxSunAt(cx - (int)(4 * k), cy - (int)(3 * k), k * 0.7f, ph * 0.7f);
                   wxCloudAt(cx + (int)(3 * k), cy + (int)(2 * k), k, C_MUTED); return; }
  if (code == 3) { wxCloudAt(cx, cy, k, C_MUTED); return; }
  if (code == 45 || code == 48) {                     // fog: drifting lines
    for (int i = 0; i < 3; i++) {
      int dx = (int)(sinf(ph * 0.9f + i) * 3);
      g.fillRect(cx - (int)(8 * k) + dx, cy - (int)(3 * k) + i * (int)(3 * k),
                 (int)(16 * k), max(1, (int)k), C_MUTED);
    }
    return;
  }
  if (code >= 71 && code <= 86) { wxSnowAt(cx, cy, k, ph, C_WHITE); return; }
  if (code >= 95) {                                   // thunder: a bolt that blinks
    wxCloudAt(cx, cy - (int)(2 * k), k, C_MUTED);
    if (fmodf(ph, 1.6f) < 0.35f) {
      float b = k;
      int x0 = cx, y0 = cy + (int)(1.2f * b);
      g.fillTriangle(x0 - (int)(1.6f * b), y0, x0 + (int)(2.4f * b), y0,
                     x0 - (int)(0.6f * b), y0 + (int)(3.4f * b), C_AMBER);
      g.fillTriangle(x0 - (int)(1.4f * b), y0 + (int)(3.0f * b),
                     x0 + (int)(1.4f * b), y0 + (int)(3.0f * b),
                     x0 + (int)(0.4f * b), y0 + (int)(6.4f * b), C_AMBER);
    }
    return;
  }
  wxRainAt(cx, cy, k, ph, C_TEAL);                     // drizzle and rain alike
}

uint16_t wxTempColour(int8_t t) {
  if (t <= 0) return C_BLUE;
  if (t <= 8) return C_TEAL;
  if (t <= 15) return C_GREEN;
  if (t <= 22) return C_AMBER;
  return C_RED;
}

bool wxIsRain(uint8_t c) { return c >= 51 && c < 71 || c == 80 || c == 81 || c == 82; }
bool wxIsSnow(uint8_t c) { return c >= 71 && c <= 86; }

void drawWeather(float ph) {
  if (!wxCount) return;                              // nothing fetched: leave the corner empty
  const int x = 92, y = 12;                          // below the volume badge, above the time
  uint32_t age = (millis() - wxAt) / 3600000UL;      // hours since the fetch
  if (age >= wxCount) return;                        // forecast has run out: hide it
  const uint8_t code = wxHour[age].code;
  const int8_t temp = wxHour[age].temp;
  wxGlyphAt(x + 19, y + 14, 1.6f, code, ph);
  char t[8];
  int v = wxUnit ? (int)roundf(temp * 1.8f + 32) : (int)temp;
  snprintf(t, sizeof(t), "%d", v);
  uint16_t tc = wxTempColour(temp);
  smallText(t, x + 37, y + 12, tc);
  int dx = x + 37 + 6 * (int)strlen(t) + 1;          // the default font has no degree glyph,
  g.drawCircle(dx, y + 13, 1, tc);                   // so the ring is drawn and the unit sits tight
  smallText(wxUnit ? "F" : "C", dx + 3, y + 12, tc);
}

#if DEBUG_WIFI
// Nothing to tell the time from yet: say how to join the setup access point instead.
// This replaces the clock, not the meters, and only while the AP is actually up.
void drawJoinScreen() {
  IPAddress ip = WiFi.softAPIP();
  char addr[28];
  snprintf(addr, sizeof(addr), "http://%u.%u.%u.%u/wifi", ip[0], ip[1], ip[2], ip[3]);
  auto centred = [](const char *s, int y, uint16_t c) {
    smallText(s, (SCR_W - 6 * (int)strlen(s)) / 2, y, c);
  };
  centred("SET UP WIFI", 2, C_MUTED);
  centerText(apName.c_str(), &FreeSansBold9pt7b, 24, C_TEAL);
  if (strlen(AP_PASS)) {
    char pw[24];
    snprintf(pw, sizeof(pw), "password %s", AP_PASS);
    centred(pw, 28, C_TEXT);
  } else {
    centred("open network", 28, C_TEXT);
  }
  centred(addr, 40, C_TEXT);
  centred("then pick your network", 56, C_MUTED);
}
#endif

void drawClock() {                     // idle screen: weather for the next hours above,
#if DEBUG_WIFI
  if (wifiState == 3) { drawJoinScreen(); return; }   // AP up: the clock has nothing to show
#endif
  const float ph = (float)(millis() / 1000);   // weather steps once a second with the clock
  time_t t = time(nullptr);
  bool ok = t > 1700000000;            // before that the RTC has never been set
  struct tm tm;
  localtime_r(&t, &tm);
  char hm[8] = "--:--", sec[4] = "--";
  if (ok) {
    snprintf(hm, sizeof(hm), "%02d:%02d", tm.tm_hour, tm.tm_min);
    snprintf(sec, sizeof(sec), "%02d", tm.tm_sec);
  }

  char in[8];
  snprintf(in, sizeof(in), "IN%d", source);
  pill(in, 0, 0, inputColor(source), C_BG);          // same corner as every other screen
  int wx = 6 + pillWidth(in);
#if DEBUG_WIFI
  if (wifiState >= 2) {                              // radio up: say so, with signal
    char wf[16];
    snprintf(wf, sizeof(wf), "WIFI %d", WiFi.RSSI());
    smallText(wf, wx, 1, C_TEAL);
  } else
#endif
  if (!radioOn) {
    smallText("WIFI OFF", wx, 1, C_MUTED);
  } else {
    smallText("WIFI", wx, 1, C_TRACK);               // armed, asleep between sync windows
  }
  if (wifiState == 2) {                              // joined: the address, on its own line
    IPAddress ip = WiFi.localIP();
    if (ip != IPAddress(0, 0, 0, 0)) {               // clear of the pill and the weather badge
      char a[16];
      snprintf(a, sizeof(a), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
      smallText(a, 0, 11, C_TRACK);
    }
  }

  drawWeather(ph);

  // The seconds sit in a slot as wide as the widest pair, so the time cannot shift
  // when a narrow pair like 11 follows a wide one like 08.
  static int secSlot = 0;
  if (!secSlot) {
    char pair[3] = {0, 0, 0};
    for (char a = '0'; a <= '9'; a++)
      for (char b = '0'; b <= '9'; b++) {
        pair[0] = a; pair[1] = b;
        int w = textWidth(pair, &FreeSansBold12pt7b);
        if (w > secSlot) secSlot = w;
      }
  }
  const int base = 77;
  int16_t tx, ty, sx, sy; uint16_t tw, th, sw, sh;
  g.setFont(&FreeSansBold24pt7b);
  g.getTextBounds(hm, 0, base, &tx, &ty, &tw, &th);
  g.setFont(&FreeSansBold12pt7b);
  g.getTextBounds(sec, 0, base, &sx, &sy, &sw, &sh);
  const int gap = 6;
  int x = (SCR_W - ((int)tw + gap + secSlot)) / 2;   // the slot, not this second's ink
  bigText(hm, &FreeSansBold24pt7b, x - tx, base, ok ? C_TEXT : C_MUTED);
  bigText(sec, &FreeSansBold12pt7b, x + (int)tw + gap - sx, base, C_TEAL);
}

// ---------------- Pop-ups ----------------
void title(const char *s, uint16_t c) {
  char in[8];
  snprintf(in, sizeof(in), "IN%d", source);
  pill(in, 0, 0, inputColor(source), C_BG);
  bigText(s, &FreeSansBold9pt7b, 6 + pillWidth(in), 15, c);
}

void bigValue(const char *s, const char *unit, uint16_t c) {
  int w = textWidth(s, &FreeSansBold24pt7b);
  int uw = unit[0] ? textWidth(unit, &FreeSansBold9pt7b) + 3 : 0;
  int x = (SCR_W - w - uw) / 2;
  bigText(s, &FreeSansBold24pt7b, x, 55, c);
  if (unit[0]) bigText(unit, &FreeSansBold9pt7b, x + w + 3, 55, C_MUTED);
}

// Bar from `origin` to `v`, both 0..1
void valueBar(float v, float origin, uint16_t c) {
  const int x = 8, w = SCR_W - 16, y = 62, h = 12;
  g.fillRoundRect(x, y, w, h, 4, C_TRACK);
  int a = x + (int)(origin * (w - 1)), b = x + (int)(v * (w - 1));
  g.fillRect(min(a, b), y + 3, abs(b - a) + 1, h - 6, c);
  g.fillRect(b - 1, y - 3, 3, h + 6, C_TEXT);
}

float barPos = 0;
void drawPopup(float dt) {
  char s[12];
  int c = source - 1;
  float target = 0, origin = 0;
  uint16_t col = C_TEAL;
  bool bar = true;

  if (muted) {
    title("Output", C_MUTED);
    bigValue("MUTE", "", C_RED);
    smallText("press PUSH to restore", (SCR_W - 6 * 21) / 2, 70, C_MUTED);
    return;
  }
  switch (mode) {
    case M_VOL:
      title("Volume", col);
      snprintf(s, sizeof(s), "%+d", chVol[c]);
      bigValue(s, "dB", C_TEXT);
      target = (chVol[c] - VOL_MIN) / (float)(volMax > VOL_MIN ? volMax - VOL_MIN : 1);
      break;
    case M_BASS:
    case M_TREB: {
      int v = mode == M_BASS ? chBass[c] : chTreb[c];
      col = mode == M_BASS ? C_ORANGE : C_BLUE;
      title(mode == M_BASS ? "Bass" : "Treble", col);
      snprintf(s, sizeof(s), "%+d", v);
      bigValue(s, "dB", C_TEXT);
      target = (v + TONE_MAX) / (2.0f * TONE_MAX); origin = 0.5f;
      break;
    }
    case M_BAL:
      col = C_LIME;
      title("Balance", col);
      if (balance == 0) snprintf(s, sizeof(s), "0");
      else snprintf(s, sizeof(s), "%c %d", balance < 0 ? 'L' : 'R', abs(balance));
      bigValue(s, "", C_TEXT);
      target = (balance + BAL_MAX) / (2.0f * BAL_MAX); origin = 0.5f;
      break;
    case M_SRC:
      bar = false;
      title("Input", inputColor(source));            // same colour as the pill
      snprintf(s, sizeof(s), "IN %d", source);
      bigValue(s, "", C_TEXT);
      for (int i = 0; i < 4; i++) {
        bool on = i == c;
        int x = 6 + i * 38;
        char n[2] = {(char)('1' + i), 0};
        if (on) {                                    // the live one wears its pill colour
          g.fillRoundRect(x, 58, 34, 20, 4, inputColor(i + 1));
          smallText(n, x + 14, 64, C_BG);
        } else {                                     // the rest keep their own colour on dark
          g.fillRoundRect(x, 58, 34, 20, 4, C_TRACK);
          smallText(n, x + 14, 64, inputColor(i + 1));
        }
      }
      break;
  }
  if (bar) {
    barPos += (target - barPos) * fminf(1.0f, dt * 18);   // quick glide
    valueBar(barPos, origin, col);
  }
}

#define TILE_W 16                                   // 10 x 4 tiles divide 160x80 exactly
#define TILE_H 20
#define TXN ((SCR_W + TILE_W - 1) / TILE_W)
#define TYN ((SCR_H + TILE_H - 1) / TILE_H)
uint32_t tileHash[TXN * TYN];
uint32_t blitUs = 0, blitMax = 0, blitBytes = 0;
bool tilesValid = false;

uint32_t tileSum(int tx, int ty) {
  int x0 = tx * TILE_W, y0 = ty * TILE_H;
  int w = SCR_W - x0 < TILE_W ? SCR_W - x0 : TILE_W;
  int h = SCR_H - y0 < TILE_H ? SCR_H - y0 : TILE_H;
  uint32_t v = 2166136261u;
  for (int y = 0; y < h; y++) {
    uint16_t *p = g.getBuffer() + (y0 + y) * SCR_W + x0;
    for (int x = 0; x < w; x++) v = (v ^ p[x]) * 16777619u;
  }
  return v;
}

void pushRect(int x, int y, int w, int h) {
  uint16_t *p = g.getBuffer() + y * SCR_W + x;
  tft.startWrite();
  tft.setAddrWindow(x, y, w, h);
  if (!panelBgr) {
    for (int r = 0; r < h; r++, p += SCR_W) tft.writePixels(p, w);
  } else {                                       // canvas is RGB; swap red and blue on the way out
    uint16_t row[SCR_W];
    for (int r = 0; r < h; r++, p += SCR_W) {
      for (int i = 0; i < w; i++) {
        uint16_t c = p[i];
        row[i] = (uint16_t)((c & 0x07E0) | (c >> 11) | ((c & 0x001F) << 11));
      }
      tft.writePixels(row, w);
    }
  }
  tft.endWrite();
}

void blit() {                                    // push only the tiles that changed
  uint32_t t0 = micros(), bytes = 0;
  bool dirty[TXN * TYN];
  for (int ty = 0; ty < TYN; ty++)
    for (int tx = 0; tx < TXN; tx++) {
      int i = ty * TXN + tx;
      uint32_t v = tileSum(tx, ty);
      dirty[i] = !tilesValid || v != tileHash[i];
      tileHash[i] = v;
    }
  tilesValid = true;
  for (int ty = 0; ty < TYN; ty++) {
    int y0 = ty * TILE_H, h = SCR_H - y0 < TILE_H ? SCR_H - y0 : TILE_H, tx = 0;
    while (tx < TXN) {
      if (!dirty[ty * TXN + tx]) { tx++; continue; }
      int x0 = tx;
      while (tx < TXN && dirty[ty * TXN + tx]) tx++;
      int x = x0 * TILE_W, w = tx * TILE_W - x;
      if (x + w > SCR_W) w = SCR_W - x;
      pushRect(x, y0, w, h);
      bytes += (uint32_t)w * h * 2;
    }
  }
  uint32_t d = micros() - t0;
  blitUs = blitUs ? (blitUs * 7 + d) / 8 : d;
  if (d > blitMax) blitMax = d;
  blitBytes = blitBytes ? (blitBytes * 7 + bytes) / 8 : bytes;
}

void applyPanel() {                            // rotation, inversion and colour order
  tft.setRotation(panelRot);
  tft.invertDisplay(panelInvert);
  tilesValid = false;                          // repaint every tile after a panel change
}

uint32_t frames = 0, diagFps = 0;
bool otaActive = false;
int otaPercent = 0;

#if OTA_ENABLE
void drawOta(int pct) {
  g.fillScreen(C_BG);
  centerText("UPDATE", &FreeSansBold12pt7b, 26, C_AMBER);
  g.drawRect(8, 34, SCR_W - 16, 14, C_TRACK);
  g.fillRect(10, 36, (SCR_W - 20) * pct / 100, 10, C_TEAL);
  char s[8];
  snprintf(s, sizeof(s), "%d%%", pct);
  centerText(s, &FreeSansBold12pt7b, 70, C_TEXT);
}

void otaRefresh(int pct) {                            // runs inside ArduinoOTA.handle()
  drawOta(pct);
  blit();
}
#endif

// ---------------- Diagnostic screen tests ----------------
// Full-frame patterns for chasing interference, drawn in place of the meter. On
// this board a large lit area can couple into the audio tap, so these run the
// panel from black to white while the web page records what the meter reads.
void drawTestPattern(uint8_t p) {
  switch (p) {
    case 1: break;                                           // black: nothing drawn
    case 2: g.fillScreen(C_WHITE); break;                    // full white
    case 3: g.fillScreen(0xF800); break;                     // red
    case 4: g.fillScreen(0x07E0); break;                     // green
    case 5: g.fillScreen(0x001F); break;                     // blue
    case 6: g.fillScreen(dim565(C_WHITE, 128)); break;       // half grey
    case 7:                                                  // checkerboard
      for (int y = 0; y < SCR_H; y += 8)
        for (int x = ((y / 8) & 1) * 8; x < SCR_W; x += 16) g.fillRect(x, y, 8, 8, C_WHITE);
      break;
    case 8:                                                  // vertical stripes, 1 on 1 off
      for (int x = 0; x < SCR_W; x += 2) g.fillRect(x, 0, 1, SCR_H, C_WHITE);
      break;
    case 9:                                                  // horizontal stripes
      for (int y = 0; y < SCR_H; y += 2) g.fillRect(0, y, SCR_W, 1, C_WHITE);
      break;
    case 10:                                                 // grey ramp, left to right
      for (int x = 0; x < SCR_W; x++)
        g.fillRect(x, 0, 1, SCR_H, dim565(C_WHITE, (uint8_t)(x * 255 / SCR_W)));
      break;
    case 11:                                                 // fine hatch: most SPI churn
      for (int y = 0; y < SCR_H; y += 2)
        for (int x = ((y / 2) & 1); x < SCR_W; x += 2) g.fillRect(x, y, 1, 1, C_WHITE);
      break;
    default:                                                 // 12: geometry, colour and text
      g.drawRect(0, 0, SCR_W, SCR_H, C_WHITE);
      g.drawRect(1, 1, SCR_W - 2, SCR_H - 2, dim565(C_WHITE, 120));
      for (int i = 0; i < 8; i++) {                          // colour bars along the bottom
        static const uint16_t bar[8] = {0xF800, 0xFC00, 0x07E0, 0x07FF,
                                        0x001F, 0xF81F, 0xFFFF, 0x0000};
        g.fillRect(i * 20, SCR_H - 12, 20, 12, bar[i]);
      }
      smallText("160x80", 2, 4, C_WHITE);
      smallText("SCREEN TEST", 2, 14, dim565(C_WHITE, 170));
      smallText("PAT 12", SCR_W - 40, 4, C_AMBER);
      break;
  }
}

void render() {
  static uint32_t last = 0;
  uint32_t now = millis();
  if (!g.getBuffer()) return;                        // no framebuffer: nothing to draw into
  if (now - last < 25) return;                       // ~40 fps
  // The cap is only there to survive a long stall (a flash write blocks for up to 800 ms);
  // it must stay above the 175 ms idle frame interval or the ballistics would run slow
  // whenever the screen drops to its idle rate.
  float dt = fminf((now - last) / 1000.0f, 0.25f);

  Meter m;
  portENTER_CRITICAL(&meterMux);
  m = shared;
  portEXIT_CRITICAL(&meterMux);
  static uint32_t clipUntil = 0;
  if (m.clipNow) clipUntil = millis() + 2000;        // the clip lamp holds for 2 s
  clipLamp = (int32_t)(clipUntil - millis()) > 0;

  // Mild power save: draw only when the picture can actually change. The clock steps once a
  // second, and an idle meter screen at five frames looks the same as one at forty.
  bool busy = m.signal || soundAcc > 0.4f || popup || muted || testPat || otaActive ||
              backlightOv >= 0;
  if (clockMode && !busy) {
    time_t ct = time(nullptr);
    struct tm ctm;
    localtime_r(&ct, &ctm);
    static int lastSec = -1;
    if (ctm.tm_sec == lastSec) return;               // the same second: nothing to redraw
    lastSec = ctm.tm_sec;
  } else if (!busy && now - last < 175) {
    return;                                          // idle meters: about six frames a second
  }

  last = now;
  frames++;
  soundAcc = constrain(soundAcc + (m.signal ? dt : -1.5f * dt), 0.0f, 5.0f);
  bool audible = soundAcc > 0.7f;                  // ~0.7 s of sound, not one stray sample
  if (audible) { lastSound = now; clockHoldUntil = 0; }   // audio ends any hold on the screen
  if (clockMode) {                                   // the idle clock yields to sustained audio;
    clockAcc = constrain(clockAcc + (audible ? dt : -2.0f * dt), 0.0f, CLOCK_WAKE_S + 1.0f);
    if (clockAcc >= CLOCK_WAKE_S) {                    // a clock picked by hand is left alone, or
      clockMode = false;                               // display hash would steal it back
      clockAcc = 0;
    }
  } else {
    clockAcc = fmaxf(0.0f, clockAcc - 2.0f * dt);      // no clock on screen: let the credit drain,
    if (!audible && now - lastSound > CLOCK_MS &&      // or picking the clock with music playing
        (int32_t)(now - clockHoldUntil) >= 0) {        // would bounce straight back to the meters
      clockMode = true;
      clockAcc = 0;
    }
  }
  for (int b = 0; b < BANDS; b++) fall(uiBand[b], m.band[b], uiPeak[b], hold[b], dt);
  fall(uiL, m.l, pkL, holdL, dt);
  fall(uiR, m.r, pkR, holdR, dt);
  // The needle has a mechanical lag, but it must not hide the ballistics: in PPM it
  // follows the envelope closely, so the fast attack and the 1.7 s fall both show; in VU
  // it keeps the lazy swing of a real movement on top of the 300 ms average.
  const float needleK = ballistics ? 55.0f : 12.0f;
  ndlL += (uiL - ndlL) * fminf(1.0f, dt * needleK);
  ndlR += (uiR - ndlR) * fminf(1.0f, dt * needleK);
  npkL = ndlL >= npkL ? ndlL : fmaxf(ndlL, npkL - 0.45f * dt);
  npkR = ndlR >= npkR ? ndlR : fmaxf(ndlR, npkR - 0.45f * dt);

  g.fillScreen(C_BG);
#if OTA_ENABLE
  if (otaActive) drawOta(otaPercent);
  else
#endif
  if (testPat) drawTestPattern(testPat);              // diagnostics take the panel
  else if (popup || muted) { drawPopup(dt); wifiTagRight(SCR_W - 1, 1); }
  else if (clockMode || view == V_CLOCK) drawClock();
  else if (view == V_BLOCKS) { drawBlocks(dt); statusBar(); }     // full-screen: bar goes on top
  else if (view == V_WATER) { drawWaterfall(dt); statusBar(); }   // spectrogram, scrolling right to left
  else if (view == V_SCOPE) { statusBar(); drawScope(m); }
  else if (view == V_XY) { statusBar(); drawXY(m); }
  else {
    statusBar();
    if (view == V_SPECTRUM) drawSpectrum();
    else if (view == V_BARS) drawBars();
    else drawNeedles();
  }
  if (!popup && !muted && !testPat) {
    volumeTag();                                      // the level rides every screen
  }
  if (!noPush) blit();                                // diagnostics can hold the last frame

  // Backlight: bright while music is playing, dim after a real pause. A short burst of noise
  // used to flip it up and down, so waking needs sustained sound, dimming needs sustained
  // quiet, and the level eases between the two rather than jumping.
  static uint32_t loudSince = 0, quietSince = 0;
  static bool blBright = true;
  bool loudNow = soundAcc > 0.6f;
  if (loudNow) { quietSince = 0; if (!loudSince) loudSince = now; }
  else         { loudSince = 0;  if (!quietSince) quietSince = now; }
  if (!blBright && loudSince && now - loudSince > 250) blBright = true;
  else if (blBright && quietSince && now - quietSince > 2500 && now - lastTouch > DIM_MS)
    blBright = false;
  dimmed = !blBright;

  int target = backlightOv == 0 ? 0
             : (backlightOv == 1 ? BL_FULL : (blBright ? BL_FULL : dimBright));
  static int blNow = BL_FULL, blSent = -1;
  if (target > blNow) blNow = min(target, blNow + 20);        // up quickly
  else if (target < blNow) blNow = max(target, blNow - 5);    // down gently
  if (blNow != blSent) { blSent = blNow; analogWrite(TFT_BLK, blNow); }
}

// ---------------- Control logic ----------------
void touch() {
  lastTouch = millis();
  popup = true;
}

void unmute() {
  if (!muted) return;
  muted = false;
  appliedVol = VOL_MIN;                              // fade back in
  hwDirty = true;
}

void selectMode(uint8_t m) {
  unmute();
  mode = m;
  touch();
}

void changeSource(int s) {
  s = constrain(s, 1, 4);
  if (s == source) return;
  source = s;
  appliedVol = VOL_MIN;                              // fade into the new input
  hwDirty = saveDirty = true;
}

void setView(uint8_t v) {                            // a chosen screen holds the panel for a while
  view = v % V_COUNT;
  if (view != V_CLOCK) {
    clockMode = false;                               // beats the idle clock
    meterView = view;
    clockHoldUntil = millis() + CLOCK_HOLD_MS;       // but the clock returns after this, silence or not
  } else {
    clockMode = false;                               // the clock, chosen: full 2.5 s of audio credit
    clockAcc = 0;                                    // before it hands back to the meters
  }
  mode = M_VOL;
  popup = false;
  lastTouch = millis();
  saveDirty = true;
}

void nextView() {                                    // meters, then the clock, round again
  unmute();
  setView(view + 1);
}

void turn(int d, bool fast) {
  unmute();
  int c = source - 1;
  switch (mode) {
    case M_VOL:  chVol[c]  = constrain(chVol[c] + (fast ? d * 3 : d), VOL_MIN, volMax); break;
    case M_BASS: chBass[c] = constrain(chBass[c] + 2 * d, -TONE_MAX, TONE_MAX); break;
    case M_TREB: chTreb[c] = constrain(chTreb[c] + 2 * d, -TONE_MAX, TONE_MAX); break;
    case M_BAL:  balance   = constrain(balance + d, -BAL_MAX, BAL_MAX); break;
    case M_SRC:  changeSource(source + d); break;
  }
  hwDirty = saveDirty = true;
  touch();
}

void handleInput() {
  if (bBas.poll(0) == 1) selectMode(M_BASS);          // 2nd button: bass
  if (bTre.poll(0) == 1) selectMode(M_TREB);          // 3rd button: treble

  uint8_t e = bBal.poll(900);                         // 4th button: screen, balance on hold
  if (e == 2) nextView();
  else if (e == 3) selectMode(M_BAL);

  e = bSrc.poll(900);                                 // 1st button: input, WiFi on hold
  if (e == 2) {
    if (popup && mode == M_SRC) { changeSource(source % 4 + 1); touch(); }
    else selectMode(M_SRC);
  } else if (e == 3) {
    wifiOn();
  }

  e = bPush.poll(1200);                              // encoder click: volume, mute
  if (e == 2) {
    if (muted) { unmute(); mode = M_VOL; touch(); }
    else if (mode != M_VOL) { mode = M_VOL; popup = false; lastTouch = millis(); }
    else { muted = true; hwDirty = true; touch(); }
  }

  noInterrupts();
  int detents = encCount / 4;
  encCount -= detents * 4;                           // keep part-steps
  interrupts();
  if (detents) {
    static uint32_t lastTurn = 0;
    uint32_t now = millis();
    bool fast = now - lastTurn < 40 || abs(detents) > 1;
    lastTurn = now;
    turn(detents, fast);
  }
}

// ---------------- WiFi debug ----------------
#if DEBUG_WIFI
WebServer web(80);
String wifiSsid, wifiPass, apName;

void loadWifi() {
  wifiSsid = WIFI_SSID;                              // baked-in credentials win
  wifiPass = WIFI_PASS;
  if (wifiSsid.length()) return;
  Preferences p;
  p.begin("net", false);                             // false: creates the namespace on first boot
  if (p.isKey("ssid")) {
    wifiSsid = p.getString("ssid", "");
    wifiPass = p.getString("pass", "");
  }
  p.end();
}

void saveWifi(const String &s, const String &p) {
  pauseDmaForFlash();
  Preferences n;
  n.begin("net", false);
  n.putString("ssid", s);
  n.putString("pass", p);
  n.end();
  resumeDmaAfterFlash();
}

bool startSta() {
  if (!wifiSsid.length()) return false;
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(true);                               // modem sleep: less RF hash into the audio tap
  WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
  return true;
}

bool startAp() {
  uint64_t mac = ESP.getEfuseMac();
  char nm[24];
  snprintf(nm, sizeof(nm), "AudioMeter-%02X%02X", (unsigned)(mac >> 8) & 0xFF, (unsigned)mac & 0xFF);
  apName = nm;
  WiFi.mode(WIFI_AP);
  return WiFi.softAP(nm, AP_PASS);
}

String whereAmI() {
  if (wifiState == 2) return "station " + WiFi.SSID() + " at " + WiFi.localIP().toString();
  if (wifiState == 3) return "setup AP " + apName + " at " + WiFi.softAPIP().toString();
  return "radio off";
}

const char *resetReason();

void handleShot() {                                  // screen grab as a BMP, so it can be checked remotely
  noteUse();
  uint16_t *buf = g.getBuffer();
  if (!buf) { web.send(503, "text/plain", "no framebuffer"); return; }
  const int W = SCR_W, H = SCR_H, stride = (W * 3 + 3) & ~3;
  uint32_t size = 54 + (uint32_t)stride * H, info = stride * (uint32_t)H;
  uint8_t hdr[54] = {0};
  hdr[0] = 'B'; hdr[1] = 'M';
  hdr[2] = size; hdr[3] = size >> 8; hdr[4] = size >> 16; hdr[5] = size >> 24;
  hdr[10] = 54;                                      // pixel data offset
  hdr[14] = 40;                                      // info header length
  hdr[18] = W; hdr[19] = W >> 8;
  hdr[22] = H; hdr[23] = H >> 8;
  hdr[26] = 1;                                       // planes
  hdr[28] = 24;                                      // bits per pixel
  hdr[34] = info; hdr[35] = info >> 8; hdr[36] = info >> 16; hdr[37] = info >> 24;
  web.setContentLength(size);
  web.send(200, "image/bmp", "");
  web.sendContent((const char *)hdr, 54);
  uint8_t row[SCR_W * 3];
  for (int y = H - 1; y >= 0; y--) {                 // BMP rows run bottom-up
    uint16_t *p = buf + y * W;
    for (int x = 0; x < W; x++) {
      uint16_t c = p[x];
      uint16_t r = (c >> 11) & 0x1F, gg = (c >> 5) & 0x3F, b = c & 0x1F;
      row[x * 3 + 0] = (b << 3) | (b >> 2);
      row[x * 3 + 1] = (gg << 2) | (gg >> 4);
      row[x * 3 + 2] = (r << 3) | (r >> 2);
    }
    web.sendContent((const char *)row, stride);
  }
}

void handleLive() {
  noteUse();
  Meter d;
  portENTER_CRITICAL(&meterMux);
  d = shared;
  portEXIT_CRITICAL(&meterMux);
  time_t t = time(nullptr);
  struct tm tm;
  localtime_r(&t, &tm);
  char clk[12] = "--:--:--";
  if (t > 1700000000) snprintf(clk, sizeof(clk), "%02d:%02d:%02d", tm.tm_hour, tm.tm_min, tm.tm_sec);
  char buf[720];
  snprintf(buf, sizeof(buf),
           "{\"l\":%d,\"r\":%d,\"pl\":%d,\"pr\":%d,\"band\":%d,\"fs\":%d,\"fps\":%lu,\"heap\":%u,"
           "\"hmin\":%u,\"gate\":%d,\"full\":%d,\"clk\":\"%s\",\"wifi\":%d,\"ip\":\"%s\",\"err\":%u,"
           "\"clock\":%d,\"snd\":%d,\"ver\":\"%s\",\"up\":%lu,\"rssi\":%d,\"at\":%d,"
           "\"os\":%d,\"dma\":%d,\"src\":%d,\"view\":%d,\"pat\":%d,\"bl\":%d,\"np\":%d,"
           "\"bright\":%d,\"dim\":%d,\"rs\":\"%s\",\"ph\":%d,\"lu\":%d,\"cl\":%d,\"ball\":%d,"
           "\"ul\":%d,\"ur\":%d}",
           (int)(d.l * 100), (int)(d.r * 100), (int)((d.maxL - d.minL) * 1000.0f),
           (int)((d.maxR - d.minR) * 1000.0f), (int)countsToMv(d.ampTop), (int)sampleRate,
           (unsigned long)diagFps, (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMinFreeHeap(),
           gateMv, fullMv, clk, (int)wifiState, WiFi.localIP().toString().c_str(),
           (unsigned)tdaErrors, clockMode ? 1 : 0, (int)(soundAcc * 10), FW_VER,
           (unsigned long)(millis() / 1000), (int)WiFi.RSSI(), (int)attenSel, (int)oversample,
           dmaActive ? 1 : 0, (int)source, (int)view, (int)testPat, (int)backlightOv,
           noPush ? 1 : 0, (int)dimBright, dimmed ? 1 : 0, resetReason(),
           (int)roundf(d.corr * 100), d.lufs > -70.0f ? (int)roundf(d.lufs * 10) : -1000,
           clipLamp ? 1 : 0, (int)ballistics,
           (int)(uiL * 100), (int)(uiR * 100));
  web.send(200, "application/json", buf);
}

void handleAct() {
  noteUse();
  if (web.hasArg("w")) {                             // wake now, or sleep until the next timer
    if (web.arg("w").toInt()) {
      radioOn = true;
      saveUiPrefs();
      wifiBegin();
      wifiLastUse = millis();
    } else {
      radioOffAt = millis() + 400;
      wifiNextWake = millis() + RESYNC_MS;
    }
  }
  if (web.hasArg("t")) configTzTime(tzStr, "162.159.200.123", "216.239.35.0", "pool.ntp.org");
  bool diag = false;
  if (web.hasArg("sc")) { testPat = constrain(web.arg("sc").toInt(), 0, 12); diag = true; }
  if (web.hasArg("np")) { noPush = web.arg("np").toInt() != 0; diag = true; }
  if (web.hasArg("bl")) { backlightOv = constrain(web.arg("bl").toInt(), -1, 1); diag = true; }
  if (web.hasArg("v")) { setView(constrain(web.arg("v").toInt(), 0, V_COUNT - 1)); saveSettings(); }
  if (web.hasArg("s")) changeSource(constrain(web.arg("s").toInt(), 1, 4));
  if (web.hasArg("restart")) {
    web.send(200, "text/plain", "restarting");
    delay(200);
    ESP.restart();
    return;
  }
  if (diag) { web.send(200, "text/plain", "ok"); return; }
  web.sendHeader("Location", "/");
  web.send(303, "text/plain", "ok");
}

const char PAGE_HEAD[] =
    "<!doctype html><html lang=en><meta charset=utf-8>"
    "<meta name=viewport content='width=device-width,initial-scale=1'>"
    "<title>Audio meter</title><style>"
    ":root{--bg:#0a0d12;--card:#151b24;--card2:#1b2330;--line:#242e3a;--ink:#e9eff7;"
    "--dim:#8b9cb0;--accent:#22d3c5}"
    "*{box-sizing:border-box;min-width:0}"
    "html,body{max-width:100%;overflow-x:hidden}"
    "body{margin:0;background:radial-gradient(900px 520px at 50% -190px,#16202c,#0a0d12 65%);"
    "color:var(--ink);font:14px/1.55 ui-sans-serif,system-ui,-apple-system,'Segoe UI',Roboto,sans-serif}"
    ".wrap{max-width:580px;margin:0 auto;padding:16px 14px 44px}"
    "header{display:flex;align-items:center;gap:10px;margin:0 0 14px;flex-wrap:wrap}"
    "header h1{font:650 16px/1.2 ui-sans-serif,system-ui;margin:0;letter-spacing:.01em}"
    ".dot{width:9px;height:9px;border-radius:50%;background:var(--accent);box-shadow:0 0 12px var(--accent)}"
    ".pill{margin-left:auto;padding:3px 9px;border-radius:999px;background:#1c2734;color:#9fb3c8;"
    "font:11px ui-monospace,SFMono-Regular,Menlo,monospace;white-space:nowrap}"
    "nav{display:flex;flex-wrap:wrap;gap:6px;margin:0 0 14px}"
    ".card,.c{background:linear-gradient(180deg,var(--card2),var(--card));border:1px solid var(--line);"
    "border-radius:14px;padding:14px;margin:0 0 12px}"
    ".card h2{margin:0 0 10px}"
    ".k,h2{font:600 11px/1.5 ui-sans-serif,system-ui;letter-spacing:.09em;text-transform:uppercase;"
    "color:var(--dim)}"
    ".v{color:var(--ink)}"
    ".n{display:flex;justify-content:space-between;align-items:baseline;gap:12px}"
    ".big{font:600 26px/1.15 ui-monospace,SFMono-Regular,Menlo,monospace;letter-spacing:-.02em}"
    ".b{height:10px;border-radius:6px;background:#1d2531;overflow:hidden;margin:7px 0}"
    ".b>i{display:block;height:100%;width:0;border-radius:6px;"
    "background:linear-gradient(90deg,#22d3c5,#7dd35b 55%,#f5b02a 82%,#ff4d55);transition:width .1s linear}"
    ".kv{display:flex;justify-content:space-between;gap:12px;padding:6px 0;border-bottom:1px solid #1b232d}"
    ".kv:last-child{border-bottom:0}"
    ".kv b{font-weight:600}"
    ".mono{font:12px/1.75 ui-monospace,SFMono-Regular,Menlo,monospace;color:var(--dim);white-space:pre-wrap}"
    "label{display:block;font-size:12px;color:var(--dim);margin:12px 0 5px}"
    "input,select{width:100%;max-width:100%;background:#0d141c;border:1px solid #28323e;border-radius:9px;"
    "padding:10px 11px;color:var(--ink);font:14px ui-sans-serif,system-ui}"
    "input:focus,select:focus{outline:0;border-color:var(--accent);box-shadow:0 0 0 3px rgba(34,211,197,.13)}"
    "input[type=file]{padding:9px;color:var(--dim)}"
    "input[type=file]::file-selector-button{background:#22303f;color:#dbe7f3;border:0;border-radius:7px;"
    "padding:8px 11px;margin-right:10px;font:600 13px ui-sans-serif,system-ui}"
    "button{width:100%;margin-top:16px;background:linear-gradient(180deg,#2ee0d0,#12b3a6);color:#06211f;"
    "border:0;border-radius:10px;padding:12px;font:650 14px ui-sans-serif,system-ui}"
    "button:active{transform:translateY(1px)}"
    "a{color:var(--accent);text-decoration:none}"
    ".b2,.btn{display:inline-flex;align-items:center;background:#1b2330;border:1px solid #2a3441;"
    "color:#cfe0f0;border-radius:9px;padding:9px 12px;margin:6px 6px 0 0;font:13px ui-sans-serif,system-ui}"
    ".b2:hover,.btn:hover{background:#222d3c;border-color:#3a4a5e}"
    ".r{display:flex;gap:10px;flex-wrap:wrap}.r>*{flex:1 1 120px;min-width:0}"
    ".hint{font-size:12px;color:#6f8199;margin-top:8px}"
    ".b{position:relative}"
    ".b>u{position:absolute;top:0;bottom:0;width:2px;background:#e9eff7;left:0}"
    ".lamp{display:inline-block;width:9px;height:9px;border-radius:50%;background:#2a3644;vertical-align:middle}"
    ".lamp.on{background:#ff4d55;box-shadow:0 0 10px #ff4d55}"
    ".sp{display:flex;align-items:stretch;gap:3px;height:90px;background:#0d141c;border-radius:9px;padding:8px}"
    ".sp>div{flex:1;position:relative;height:100%;background:#161f2b;border-radius:3px;overflow:hidden}"
    ".sp b{position:absolute;left:0;right:0;bottom:0;height:0;background:linear-gradient(0deg,#22d3c5,#7dd35b 55%,#f5b02a 82%,#ff4d55)}"
    ".sp i{position:absolute;left:0;right:0;height:2px;bottom:0;background:#e9eff7;opacity:.9}"
    "@media(min-width:620px){.wrap{padding-top:26px}}"
    "</style><div class=wrap><header><span class=dot></span><h1>Audio meter</h1>"
    "<span class=pill id=fw>meter</span></header>";

// Text going into HTML has to survive an SSID with quotes or angle brackets in it.
String htmlEscape(const String &in) {
  String o;
  for (unsigned i = 0; i < in.length(); i++) {
    char c = in[i];
    if (c == '&')       o += "&amp;";
    else if (c == '<')  o += "&lt;";
    else if (c == '>')  o += "&gt;";
    else if (c == '"')  o += "&quot;";
    else if (c == '\'') o += "&#39;";
    else                o += c;
  }
  return o;
}

// The header pill is filled from /live on every page, even the ones with no polling.
String liveHeaderJs() {
  return F("<script>fetch('/live').then(r=>r.json()).then(d=>{"
           "document.getElementById('fw').textContent='online '+d.clk;}).catch(e=>{});</script>");
}

// The same navigation on every page, so the meter reads as one little site.
String navBar() {
  return F("<nav><a class=b2 href='/'>dashboard</a><a class=b2 href='/meter'>meters</a>"
           "<a class=b2 href='/setup'>setup</a>"
           "<a class=b2 href='/diag'>diagnostics</a><a class=b2 href='/wifi'>wifi</a>"
           "<a class=b2 href='/update'>firmware</a></nav>");
}

// Live meter push: the browser opens a WebSocket on port 81 and redraws on each frame.
String wsJs() {
  return F("<script>(function(){function go(){try{"
           "const w=new WebSocket((location.protocol=='https:'?'wss://':'ws://')+location.hostname+':81');"
           "w.onmessage=e=>{try{if(window.onMeter)onMeter(JSON.parse(e.data));}catch(x){}};"
           "w.onclose=()=>setTimeout(go,1500);w.onerror=()=>{try{w.close();}catch(x){}};"
           "}catch(x){setTimeout(go,1500);}}go();})();</script>");
}

// <option> for a value/current pair, so the config form stays readable.
String option(int value, int current, const char *label) {
  return "<option value=" + String(value) + (value == current ? " selected>" : ">") + label +
         "</option>";
}

void handleRoot() {
  noteUse();
  String h = PAGE_HEAD;
  h += navBar();

  h += F("<div class=card><h2>Levels</h2>"
         "<div class=n><span class=k>left</span><span class=big id=lv>-</span></div>"
         "<div class=b><i id=lb></i><u id=lpk></u></div>"
         "<div class=n><span class=k>right</span><span class=big id=rv>-</span></div>"
         "<div class=b><i id=rb></i><u id=rpk></u></div>"
         "<div class=kv><span>ballistics</span><b id=ball>-</b></div>"
         "<div class=kv><span>clip</span><b><span id=clamp class=lamp></span> <span id=cltx>ok</span></b></div>"
         "<div class=kv><span>short-term loudness</span><b id=lu>-</b></div>"
         "<div class=kv><span>phase correlation</span><b id=ph>-</b></div>"
         "</div>");

  h += F("<div class=card><h2>Spectrum</h2><div class=sp id=sp>");
  for (int b = 0; b < BANDS; b++) h += String(F("<div id=b")) + String(b) + F("><b></b><i></i></div>");
  h += F("</div><div class=hint>Bars are the live bands; the white line is peak hold.</div></div>");

  h += F("<div class=card><h2>Now</h2>"
         "<div class=kv><span>clock</span><b id=clk>-</b></div>"
         "<div class=kv><span>network</span><b id=net>-</b></div>"
         "<div class=kv><span>input</span><b id=io>-</b></div>"
         "<div class=kv><span>gate / full scale</span><b>");
  h += String(gateMv) + " / " + String(fullMv);
  h += F(" mV</b></div></div>");

  h += F("<div class=card><h2>Radio</h2>"
         "<a class=b2 href='/act?w=1'>wake WiFi</a>"
         "<a class=b2 href='/act?w=0'>sleep now</a>"
         "<a class=b2 href='/act?t=1'>sync time</a>"
         "<a class=b2 href='/act?restart=1'>restart</a>"
         "<div class=hint>The radio holds for the minutes set on <a href='/setup'>setup</a>, then "
         "sleeps until the 6-hour re-time. Hold <b>SRC</b> on the meter for a second to wake it.</div></div>");

  h += F("<div class=card><h2>Settings</h2>"
         "<a class=b2 href='/meter'>meter and display</a>"
         "<a class=b2 href='/setup'>panel, clock and radio</a>"
         "<a class=b2 href='/diag'>diagnostics</a></div>");

  h += F("<script>const $=i=>document.getElementById(i);"
         "window.onMeter=function(d){"
         "$('lb').style.width=d.l+'%';$('lv').textContent=d.l+'%';$('lpk').style.left=Math.min(100,d.pl)+'%';"
         "$('rb').style.width=d.r+'%';$('rv').textContent=d.r+'%';$('rpk').style.left=Math.min(100,d.pr)+'%';"
         "for(let i=0;i<14;i++){const c=$('b'+i);if(!c)continue;"
         "c.firstChild.style.height=Math.min(100,d.b[i])+'%';c.lastChild.style.bottom=Math.min(100,d.p[i])+'%';}"
         "$('ball').textContent=d.ball?'PPM':'VU';"
         "$('clamp').className='lamp'+(d.cl?' on':'');$('cltx').textContent=d.cl?'clip':'ok';"
         "$('lu').textContent=d.lu<=-999?'--':(d.lu/10).toFixed(1)+' LUFS';"
         "$('ph').textContent=(d.ph/100).toFixed(2);"
         "$('clk').textContent=d.clk;"
         "$('net').textContent=(d.wifi==2?'station ':'off ')+location.hostname;"
         "$('io').textContent='in '+d.src+'  '+(d.snd>0?'signal':'quiet');"
         "$('fw').textContent='online '+d.clk;};</script>");
  h += wsJs();
  h += F("</div>");
  web.send(200, "text/html", h);
}

// All meter, display and ballistics settings, on their own page.
void handleMeterPage() {
  noteUse();
  static const char *viewName[V_COUNT] = {"spectrum + levels", "big level bars", "needle meters",
                                          "blocks", "waterfall", "scope (raw window)",
                                          "X-Y Lissajous", "clock only"};
  String h = PAGE_HEAD;
  h += navBar();
  h += F("<div class=card><h2>Meter and display</h2>"
         "<div class=hint style='margin-top:0'>Live levels, loudness, phase and the spectrum are on "
         "the <a href='/'>dashboard</a>. Panel, clock and radio settings are on "
         "<a href='/setup'>setup</a>.</div></div>");

  h += F("<form action=/setsave><input type=hidden name=ret value=meter>");

  h += F("<div class=card><h2>Meter scale</h2>"
         "<label>silence gate, mV</label><input name=n type=number value='");
  h += String(gateMv);
  h += F("'><label>full scale, mV</label><input name=f type=number value='");
  h += String(fullMv);
  h += F("'><label>spectrum floor, mV</label><input name=b type=number value='");
  h += String(floorMv);
  h += F("'><label>averaging</label><select name=o>");
  static const char *osLabel[4] = {"1, 2 when quiet", "2", "4", "8"};
  const int osv[4] = {1, 2, 4, 8};
  for (int i = 0; i < 4; i++)
    h += "<option value=" + String(osv[i]) + (oversample == osv[i] ? " selected>" : ">")
       + osLabel[i] + "</option>";
  h += F("</select>"
         "<div class=hint>Averaging trades sample rate for a quieter reading. At 1 read the meter "
         "adds the second read in quiet passages and drops it when the level rises.</div>"
         "<a class=b2 href='/gate'>set the gate from the noise</a>"
         "<div class=hint>Pause the music first.</div></div>");

  h += F("<div class=card><h2>Display</h2><label>meter style</label><select name=v>");
  for (int i = 0; i < V_COUNT; i++)
    h += "<option value=" + String(i) + (view == i ? " selected>" : ">") + viewName[i] + "</option>";
  h += F("</select><label>scope window</label><select name=t>");
  static const int msOpt[4] = {2, 5, 10, 20};
  for (int i = 0; i < 4; i++)
    h += "<option value=" + String(msOpt[i]) + (scopeMs == msOpt[i] ? " selected>" : ">")
       + String(msOpt[i]) + " ms</option>";
  h += F("</select><label>idle brightness, 5-255</label><input name=d type=number min=5 max=255 value='");
  h += String(dimBright);
  h += F("'><div class=hint>The spectrum and blocks views show peak-hold marks. The scope and X-Y "
         "views are triggered on the waveform, so they stand still, and both auto-gain to the "
         "signal. The scope window is how much audio fills the width: shorter shows fewer cycles "
         "of a tone, longer shows the envelope of a phrase. X-Y also shows phase and loudness."
         "</div></div>");

  h += F("<div class=card><h2>Ballistics</h2><label>meter response</label><select name=q>");
  h += option(0, ballistics, "VU (300 ms average)");
  h += option(1, ballistics, "PPM (fast attack, 20 dB in 1.7 s fall)");
  h += F("</select><div class=hint>VU suits average level. PPM shows short peaks at once and falls "
         "slowly. Peak hold and the clip lamp work in both.</div></div>");

  h += F("<button type=submit>save meter settings</button></form>");
  h += liveHeaderJs();
  h += F("</div>");
  web.send(200, "text/html", h);
}

void handleScan() {
  noteUse();
  String s = "sda " + String(digitalRead(21)) + " scl " + String(digitalRead(22)) + "\n";
  bool found = false;
  for (uint8_t a = 0x08; a < 0x78; a++) {
    Wire.beginTransmission(a);
    uint8_t e = Wire.endTransmission();
    if (e == 0) { s += "ACK 0x" + String((unsigned)a, HEX) + "\n"; found = true; }
    else if (a == TDA_ADDR) s += "0x" + String((unsigned)a, HEX) + " err " + String((unsigned)e) + "\n";
  }
  if (!found) s += "nothing responded\n";
  web.send(200, "text/plain", s);
}

const char *resetReason() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "power on";
    case ESP_RST_EXT: return "external pin";
    case ESP_RST_SW: return "software restart";
    case ESP_RST_PANIC: return "PANIC (crash)";
    case ESP_RST_INT_WDT: return "interrupt watchdog";
    case ESP_RST_TASK_WDT: return "task watchdog";
    case ESP_RST_WDT: return "other watchdog";
    case ESP_RST_BROWNOUT: return "brownout";
    case ESP_RST_DEEPSLEEP: return "deep sleep";
    default: return "unknown";
  }
}

void handleSetup() {
  noteUse();
  Meter d;
  portENTER_CRITICAL(&meterMux);
  d = shared;
  portEXIT_CRITICAL(&meterMux);
  int pkL = (int)((d.maxL - d.minL) * 1000.0f), pkR = (int)((d.maxR - d.minR) * 1000.0f);
  String h = PAGE_HEAD;
  h += navBar();

  h += F("<div class=card><h2>Live</h2>");
  h += "<div class=kv><span>peak</span><b>" + String(pkL) + " / " + String(pkR) + " mV</b></div>";
  h += "<div class=kv><span>strongest band</span><b>" + String((int)countsToMv(d.ampTop))
     + " mV</b></div>";
  h += "<div class=kv><span>level</span><b>" + String((int)(d.l * 100)) + " %</b></div>";
  h += "<div class=kv><span>DC offset</span><b>" + String(countsToMv(d.dcL) / 1000, 2) + " V / "
     + String(countsToMv(d.dcR) / 1000, 2) + " V</b></div>";
  h += "<div class=kv><span>swing</span><b>" + String(d.minL, 2) + "-" + String(d.maxL, 2)
     + " V / " + String(d.minR, 2) + "-" + String(d.maxR, 2) + " V</b></div>";
  h += "<div class=kv><span>RMS</span><b>" + String(d.rmsLv, 3) + " / " + String(d.rmsRv, 3)
     + " V</b></div></div>";

  h += F("<div class=card><h2>Sampling</h2>");
  h += "<div class=kv><span>input range</span><b>"
     + String(fullScaleMv[attenSel] / 1000.0f, 1) + " V peak, fixed</b></div>";
  h += "<div class=kv><span>rate</span><b>" + String((int)sampleRate) + " Hz</b></div>";
  h += "<div class=kv><span>averaging</span><b>"
     + (dmaActive ? String("x") + String(ADC_DECIM) + " trimmed mean (DMA)"
                  : (oversample <= 1 ? String("1 read, 2 when quiet") : String(oversample) + " reads"))
     + "</b></div>";
  h += "<div class=kv><span>path</span><b>" + String(dmaActive ? "DMA" : "software") + "</b></div>";
  h += "<div class=kv><span>counters</span><b>" + String((unsigned long)dmaReads) + " reads, "
     + String((unsigned long)dmaConv) + " points</b></div>";
  h += "<div class=kv><span>pool overruns</span><b>" + String((unsigned long)dmaOvf) + "</b></div>";
  h += "<div class=kv><span>last word</span><b>0x" + String((unsigned long)dmaWord, HEX)
     + "</b></div>";
  if (d.maxL > 0.995f * fullScaleMv[attenSel] / 1000)
    h += F("<div class=kv><span>clipping</span><b style='color:#ff4d55'>yes</b></div>");
  h += F("</div>");

  h += F("<div class=card><h2>Frame</h2>");
  h += "<div class=kv><span>blit</span><b>" + String(blitUs / 1000.0, 1) + " ms, max "
     + String(blitMax / 1000.0, 1) + " ms</b></div>";
  h += "<div class=kv><span>pushed</span><b>" + String((unsigned long)(blitBytes * 100 / (SCR_W * SCR_H * 2)))
     + "% of the canvas at " + String(TFT_SPI_HZ / 1000000) + " MHz</b></div>";
  h += "<div class=kv><span>rate</span><b>" + String((unsigned long)diagFps) + " fps</b></div>";
  h += F("</div>");

  h += F("<form action=/setsave><input type=hidden name=ret value=setup>");
  h += F("<div class=card><h2>Panel and clock</h2><label>timezone (POSIX TZ)</label>"
         "<input name=z maxlength=47 value='");
  h += tzStr;
  h += F("'><div class=hint>GMT0BST,M3.5.0/1,M10.5.0/2 (UK) &middot; "
         "CET-1CEST,M3.5.0,M10.5.0/3 (central Europe) &middot; EST5EDT,M3.2.0,M11.1.0 (US east)</div>"
         "<div class=r><div><label>inversion</label><select name=i>");
  h += option(0, panelInvert, "off") + option(1, panelInvert, "on");
  h += F("</select></div><div><label>colour order</label><select name=g>");
  h += option(0, panelBgr, "RGB") + option(1, panelBgr, "BGR");
  h += F("</select></div></div><div class=r><div><label>rotation</label><select name=r>");
  h += option(1, panelRot, "landscape") + option(3, panelRot, "landscape, flipped");
  h += F("</select></div><div><label>panel init, read at boot</label><select name=p>");
  h += option(0, panelInitSel, "160x80, 24/0")
     + option(1, panelInitSel, "160x80 FPC, 26/1");
  h += F("</select></div></div>"
         "<label>keep WiFi up after the last request, minutes</label>"
         "<input name=k type=number min=1 max=180 value='");
  h += String((unsigned long)(radioHoldMs / 60000));
  h += F("'><div class=hint>Longer is easier to flash and to watch from a browser; shorter "
         "saves power.</div></div>");

  h += F("<div class=card><h2>Protection and weather</h2>"
         "<label>maximum volume, dB (the dial cannot pass this)</label>"
         "<input name=m type=number min=-55 max=30 value='");
  h += String(volMax);
  h += F("'><div class=hint>At the ceiling the amplifier sits at unity gain or below.</div>"
         "<label>temperature</label><select name=u>");
  h += option(0, wxUnit, "Celsius") + option(1, wxUnit, "Fahrenheit");
  h += F("</select><div class=r><div><label>latitude</label>"
         "<input name=la type=number step=0.0001 value='");
  h += String(wxLat, 4);
  h += F("'></div><div><label>longitude</label><input name=lo type=number step=0.0001 value='");
  h += String(wxLon, 4);
  h += F("'></div></div><div class=hint>0, 0 turns the weather corner off. The forecast comes "
         "from Open-Meteo at each radio wake.</div></div>");

  h += F("<button type=submit>save panel settings</button>"
         "<div class=hint>The init table is applied at boot. <a href='/act?restart=1'>restart now</a>."
         " Meter scale, display and ballistics are on the <a href='/meter'>meters</a> page.</div></form>");

  h += F("<div class=card><h2>Meter and display</h2><a class=b2 href='/meter'>meter settings</a>"
         "<div class=hint>Scale, meter style, ballistics and brightness live on their own page.</div></div>");

  h += F("<div class=card><h2>Firmware</h2><a class=b2 href='/update'>upload a new build</a>"
         "<a class=b2 href='/act?restart=1'>restart</a></div>");
  h += liveHeaderJs();
  h += F("</div>");
  web.send(200, "text/html", h);
}

void handleDiag() {
  noteUse();
  String h = PAGE_HEAD;
  h += navBar();
  h += F("<div class=c><h2>Status, live</h2>"
         "<div class=v id=st style='white-space:pre-wrap;font-size:12px'></div></div>");

  static const char *pn[13] = {"off", "black", "white", "red", "green", "blue", "grey 50%",
                               "checker", "v stripes", "h stripes", "grey ramp", "hatch",
                               "geometry"};
  h += F("<div class=c><h2>Screen test pattern</h2>");
  for (int i = 0; i < 13; i++) {
    h += "<a class=b2 href='#' onclick='return act(\"sc=" + String(i) + "\")'>";
    h += pn[i];
    h += "</a>";
  }
  h += F("</div>");

  h += F("<div class=c><h2>Isolate the cause</h2>"
         "<a class=b2 href='#' onclick='return act(\"bl=0\")'>backlight off</a>"
         "<a class=b2 href='#' onclick='return act(\"bl=1\")'>backlight full</a>"
         "<a class=b2 href='#' onclick='return act(\"bl=-1\")'>backlight auto</a>"
         "<a class=b2 href='#' onclick='return act(\"np=1\")'>freeze the SPI</a>"
         "<a class=b2 href='#' onclick='return act(\"np=0\")'>resume the SPI</a>"
         "<div class=hint style='margin-top:9px'>Freezing the SPI stops the frames "
         "changing while the panel keeps its last picture, which separates the light from the "
         "bus. Backlight off with a black screen is the quietest state the board can be in.</div>"
         "</div>");

  h += F("<div class=c><h2>Noise under each screen</h2>"
         "<button onclick='sweep()'>run every test</button>"
         "<a class=b2 href='#' onclick='return measureCurrent()'>measure the current screen</a>"
         "<div id=out style='white-space:pre-wrap;font-size:12px;margin-top:9px'></div>"
         "<div class=hint style='margin-top:9px'>Disconnect the input and select that "
         "source first: every figure is the meter's own reading averaged over four seconds. A "
         "sweep takes about a minute.</div></div>");

  h += F("<div class=c><h2>Reading the sweep</h2>"
         "<div style='font-size:12.5px;color:#9fb3c8'>"
         "<b>black, backlight off</b> is the floor the wiring and ADC alone produce. "
         "<b>black</b> adds the backlight. <b>black, frozen SPI</b> adds the bus with no change to "
         "the picture. <b>white</b> adds the lit area. "
         "If black is already noisy the display is not the cause. If only white is noisy, the "
         "coupling is the light itself and the fix is less lit area or a dimmer panel; if the "
         "stripes and the hatch are worse than the ramp, it is the SPI traffic instead, which is "
         "why the brighter screens here stay dim and full-field."
         "</div></div>");

  h += F("<script>"
         "const st=document.getElementById('st'),out=document.getElementById('out'),"
         "fw=document.getElementById('fw');"
         "const P=[[1,'black'],[2,'white'],[3,'red'],[4,'green'],[5,'blue'],[6,'grey 50%'],"
         "[7,'checker 8px'],[8,'v stripes'],[9,'h stripes'],[10,'grey ramp'],[11,'hatch 1px'],"
         "[12,'geometry']];"
         "async function act(q){try{await fetch('/act?'+q);}catch(e){}return false;}"
         "async function lv(){try{return await(await fetch('/live')).json();}catch(e){return null;}}"
         "function rep(d){return ['fw   '+d.ver+'  up '+d.up+' s  reset '+d.rs,"
         "'heap '+(d.heap/1024).toFixed(0)+'K, low '+(d.hmin/1024).toFixed(0)+'K  rssi '+d.rssi+"
         "'  wifi '+d.wifi+'  clock '+d.clk,"
         "'adc  '+d.fs+' Hz  range '+d.at+'  avg '+d.os+'  dma '+d.dma+'  gate '+d.gate+"
         "' mV  full '+d.full+' mV  err '+d.err,"
         "'lvl  L '+d.l+'%  R '+d.r+'%  peak '+d.pl+'/'+d.pr+' mV  band '+d.band+' mV  snd '+"
         "(d.snd/10),"
         "'pnl  view '+d.view+'  pattern '+d.pat+'  backlight '+d.bl+'  freeze '+d.np+"
         "'  bright '+d.bright+'  '+d.fps+' fps']"
         ".join(String.fromCharCode(10));}"
         "async function tick(){const d=await lv();if(d){st.textContent=rep(d);"
         "fw.textContent='online '+d.clk;}}"
         "setInterval(tick,1000);tick();"
         "async function sample(ms){"
         "const t0=Date.now(),L=[],R=[],S=[];"
         "while(Date.now()-t0<ms){const d=await lv();"
         "if(d){L.push(d.l);R.push(d.r);S.push(d.snd/10);}"
         "await new Promise(r=>setTimeout(r,250));}"
         "const mn=a=>a.length?a.reduce((x,y)=>x+y,0)/a.length:0,mx=a=>a.length?Math.max(...a):0;"
         "return {l:mn(L).toFixed(1),lx:mx(L),r:mn(R).toFixed(1),rx:mx(R),s:mx(S).toFixed(1)};}"
         "function table(rows){const NL=String.fromCharCode(10);"
         "let t='pattern'.padEnd(17)+'L mean'.padStart(8)+'L max'.padStart(7)+'R mean'.padStart(8)+"
         "'R max'.padStart(7)+'snd'.padStart(6)+NL;"
         "for(const r of rows){t+=r[0].padEnd(17)+String(r[1].l).padStart(8)+"
         "String(r[1].lx).padStart(7)+String(r[1].r).padStart(8)+String(r[1].rx).padStart(7)+"
         "String(r[1].s).padStart(6)+NL;}"
         "out.textContent=t;}"
         "async function measure(sc,extra){await act('sc='+sc+(extra?'&'+extra:''));"
         "await new Promise(r=>setTimeout(r,1500));return await sample(4000);}"
         "async function measureCurrent(){out.textContent='measuring...';"
         "table([['current screen',await sample(4000)]]);}"
         "async function sweep(){out.textContent='running, about a minute...';const rows=[];"
         "rows.push(['black, backlight off',await measure(1,'bl=0')]);await act('bl=-1');"
         "rows.push(['black, frozen SPI',await measure(1,'np=1')]);await act('np=0');"
         "rows.push(['white, frozen SPI',await measure(2,'np=1')]);await act('np=0');"
         "for(const p of P){rows.push([p[1],await measure(p[0])]);}"
         "await act('sc=0&bl=-1&np=0');table(rows);}"
         "</script>");
  h += F("</div>");
  web.send(200, "text/html", h);
}

void handleSampler() {
  noteUse();
#if ADC_DMA
  if (web.hasArg("m")) samplerReq = web.arg("m").toInt() ? 1 : 0;
  if (!samplerReq) saveUiPrefs();                    // turning DMA off sticks immediately
#endif
  web.sendHeader("Location", "/setup");
  web.send(303, "text/plain", samplerReq ? "dma\n" : "software\n");
}

void handleSetSave() {
  noteUse();
  if (web.hasArg("n")) gateMv  = constrain(web.arg("n").toInt(), 0, 3000);
  if (web.hasArg("f")) fullMv  = constrain(web.arg("f").toInt(), 50, 3000);
  if (web.hasArg("b")) floorMv = constrain(web.arg("b").toInt(), 0, 3000);
  if (web.hasArg("o")) oversample = constrain(web.arg("o").toInt(), 1, 8);
  if (web.hasArg("v")) setView(constrain(web.arg("v").toInt(), 0, V_COUNT - 1));
  if (web.hasArg("q")) ballistics = web.arg("q").toInt() ? 1 : 0;
  if (web.hasArg("t")) scopeMs = scopeMsSnap(web.arg("t").toInt());
  if (web.hasArg("u")) { wxUnit = web.arg("u").toInt() ? 1 : 0; saveUiPrefs(); }
  if (web.hasArg("k")) {
    radioHoldMs = (uint32_t)constrain(web.arg("k").toInt(), 1, 180) * 60000UL;
    saveUiPrefs();
  }
  if (web.hasArg("la")) wxLat = constrain(web.arg("la").toFloat(), -90.0f, 90.0f);
  if (web.hasArg("lo")) wxLon = constrain(web.arg("lo").toFloat(), -180.0f, 180.0f);
  if (web.hasArg("d")) dimBright = constrain(web.arg("d").toInt(), 5, 255);
  if (web.hasArg("z")) {                             // POSIX TZ string, printable only
    String z = web.arg("z");
    bool ok = z.length() && z.length() < sizeof(tzStr);
    for (unsigned i = 0; ok && i < z.length(); i++) {
      char ch = z[i];
      if (ch < 0x20 || ch > 0x7e || ch == 0x27 || ch == 0x22 || ch == 0x3c || ch == 0x3e) ok = false;
    }
    if (ok) { z.toCharArray(tzStr, sizeof(tzStr)); applyTimezone(); }
  }
  if (web.hasArg("m")) {
    volMax = constrain(web.arg("m").toInt(), VOL_MIN, VOL_MAX);
    clampVolume();
    hwDirty = true;                                 // let the chip follow a lower ceiling
  }
  if (web.hasArg("i")) { panelInvert = web.arg("i").toInt() ? 1 : 0; applyPanel(); }
  if (web.hasArg("g")) { panelBgr = web.arg("g").toInt() ? 1 : 0; applyPanel(); }
  if (web.hasArg("r")) {
    int r = web.arg("r").toInt();                    // landscape only: the canvas is 160x80
    if (r == 1 || r == 3) { panelRot = r; applyPanel(); }
  }
  if (web.hasArg("p")) panelInitSel = web.arg("p").toInt() ? 1 : 0;   // next boot
  if (fullMv < gateMv + 50) fullMv = gateMv + 50;
  saveUiPrefs();
  saveSettings();
  String back = web.hasArg("ret") ? web.arg("ret") : "";
  web.sendHeader("Location", back == "meter" ? "/meter" : (back == "setup" ? "/setup" : "/"));
  web.send(303, "text/plain", "saved");
}

void handleAutoGate() {                              // set the gate just above what silence reads now
  noteUse();
  Meter d;
  portENTER_CRITICAL(&meterMux);
  d = shared;
  portEXIT_CRITICAL(&meterMux);
  float pk = fmaxf(d.maxL - d.minL, d.maxR - d.minR) * 1000.0f;
  gateMv  = constrain((int)(pk * 2) + 10, 10, 3000);
  floorMv = constrain((int)(countsToMv(d.ampTop) * 2) + 2, 2, 3000);
  if (fullMv < gateMv + 50) fullMv = gateMv + 50;
  saveUiPrefs();
  web.sendHeader("Location", "/meter");
  web.send(303, "text/plain", "gate set\n");
}

void handleUpdateForm() {
  noteUse();
  String h = PAGE_HEAD;
  h += navBar();
  h += F("<div class=card><h2>Firmware update</h2>"
         "<form method=post action=/update enctype=multipart/form-data>"
         "<label>build file</label><input type=file name=firmware>"
         "<button type=submit>upload and reboot</button></form>"
         "<script>document.querySelector('input[type=file]').onchange=e=>{"
         "const f=e.target.files[0];if(f)document.querySelector('form').action='/update?size='+f.size;};</script>"
         "<div class=hint>Send the .pio/build/esp32dev/firmware.bin file. The upload rides the same "
         "connection as this page, so the radio cannot drop it mid-transfer. The panel bar "
         "moves with the bytes received.</div></div>");
  h += liveHeaderJs();
  h += F("</div>");
  web.send(200, "text/html", h);
}

static bool otaPaused = false;                        // DMA is paused for the upload
static size_t otaTotal = 0, otaDone = 0;
void handleUpdateUpload() {
  noteUse();
  HTTPUpload &u = web.upload();
  if (u.status == UPLOAD_FILE_START) {
    Serial.printf("update: %s\n", u.filename.c_str());
    if (!otaPaused) { pauseDmaForFlash(); otaPaused = true; }
    otaActive = true;
    otaPercent = 0;
    otaDone = 0;
    otaTotal = web.hasArg("size") ? (size_t)web.arg("size").toInt() : 0;
    if (!otaTotal) {                                 // no size from the form: estimate it
      size_t cl = web.clientContentLength();         // file plus multipart framing
      otaTotal = cl > 256 ? cl - 200 : 0;
    }
    otaRefresh(0);
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) Update.printError(Serial);
  } else if (u.status == UPLOAD_FILE_WRITE) {
    if (Update.write(u.buf, u.currentSize) != u.currentSize) Update.printError(Serial);
    otaDone += u.currentSize;
    if (otaTotal) {                                  // move the bar as the bytes arrive
      int pct = (int)((uint64_t)otaDone * 100 / otaTotal);
      if (pct > 99) pct = 99;
      if (pct != otaPercent) { otaPercent = pct; otaRefresh(pct); }
    }
  } else if (u.status == UPLOAD_FILE_END) {
    if (Update.end(true)) {
      otaPercent = 100;
      otaRefresh(100);
    } else {
      Update.printError(Serial);
    }
    if (otaPaused) { resumeDmaAfterFlash(); otaPaused = false; }
  } else if (u.status == UPLOAD_FILE_ABORTED) {
    Update.abort();
    otaActive = false;
    if (otaPaused) { resumeDmaAfterFlash(); otaPaused = false; }
  }
}

void handleUpdateDone() {
  noteUse();
  if (otaPaused) { resumeDmaAfterFlash(); otaPaused = false; }
  bool ok = !Update.hasError();
  web.sendHeader("Connection", "close");
  web.send(200, "text/plain", ok ? "flashed, rebooting\n" : "update failed, still running\n");
  if (ok) rebootAt = millis() + 2500;                // let the reply leave before restarting
  else otaActive = false;
}

void handleWifiForm() {
  noteUse();
  int n = WiFi.scanNetworks();                       // sorted by signal, strongest first
  String h = PAGE_HEAD;
  h += navBar();
  h += F("<div class=card><h2>Network</h2>");
  h += whereAmI();
  h += F("<form action=/wifisave><label>network name</label>"
         "<input id=s name=s list=nets placeholder='network name' value='");
  h += htmlEscape(wifiSsid);
  h += F("'><datalist id=nets>");
  for (int i = 0; i < n; i++) h += "<option>" + htmlEscape(WiFi.SSID(i)) + "</option>";
  h += F("</datalist><label>password</label>"
         "<input id=p name=p type=password placeholder='password'>"
         "<button type=submit>save and reboot</button></form>"
         "<div class=hint>Pick one from the scan below, or type a hidden network's name.</div>"
         "</div>");

  h += F("<div class=card><h2>Networks in range</h2>");
  if (n <= 0) {
    h += F("<div class=hint>Nothing found. The radio may have only just woken - "
           "<a href='/wifi'>scan again</a>.</div>");
  } else {
    int shown = 0;
    for (int i = 0; i < n && shown < 12; i++) {
      String ssid = WiFi.SSID(i);
      if (!ssid.length()) continue;
      shown++;
      int rssi = WiFi.RSSI(i);
      bool open = WiFi.encryptionType(i) == WIFI_AUTH_OPEN;
      int bars = rssi > -55 ? 4 : (rssi > -67 ? 3 : (rssi > -78 ? 2 : 1));
      h += "<div class=kv><a href='#' class=pick data-s=\"" + htmlEscape(ssid) + "\">"
         + htmlEscape(ssid) + "</a><b>";
      for (int k = 0; k < 4; k++) h += k < bars ? "&#9608;" : "&#9612;";
      h += " " + String(rssi) + " dBm " + (open ? "open" : "locked") + "</b></div>";
    }
    if (!shown) h += F("<div class=hint>Only hidden networks answered. Type the name above.</div>");
  }
  h += F("<div class=hint>A scan interrupts the link for a second, so the page may blink. "
         "<a href='/wifi'>scan again</a></div></div>");

  h += F("<script>document.querySelectorAll('.pick').forEach(a=>a.onclick=e=>{"
         "e.preventDefault();document.getElementById('s').value=a.dataset.s;"
         "document.getElementById('p').focus();});</script>");
  h += liveHeaderJs();
  h += F("</div>");
  web.send(200, "text/html", h);
}

void handleWifiSave() {
  noteUse();
  String s = web.arg("s"), p = web.arg("p");
  if (!s.length()) { web.send(400, "text/plain", "network name required\n"); return; }
  saveWifi(s, p);
  web.send(200, "text/plain", "saved " + s + ", rebooting\n");
  delay(400);
  ESP.restart();
}

// ---------------- WebSocket meter push (port 81) ----------------
WiFiServer wsSrv(81);
WiFiClient wsCli;
uint32_t wsLast = 0;

void wsBegin() { wsSrv.begin(); wsSrv.setNoDelay(true); }
void wsStop() { wsSrv.stop(); wsCli.stop(); }

void wsAccept() {
  if (!wsSrv.hasClient()) return;
  WiFiClient c = wsSrv.accept();
  if (!c) return;
  String req;
  uint32_t t0 = millis();
  while (millis() - t0 < 600) {                      // read the HTTP upgrade request
    while (c.available()) {
      char ch = (char)c.read();
      req += ch;
      if (req.endsWith("\r\n\r\n")) break;
    }
    if (req.endsWith("\r\n\r\n")) break;
  }
  int ki = req.indexOf("Sec-WebSocket-Key:");
  if (ki < 0) { c.stop(); return; }
  int ke = req.indexOf("\r\n", ki);
  if (ke < 0) { c.stop(); return; }
  String key = req.substring(ki + 18, ke);
  key.trim();
  key += "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";
  uint8_t hash[20];
  mbedtls_sha1((const unsigned char *)key.c_str(), key.length(), hash);
  String acc = base64::encode(hash, 20);
  wsCli.stop();
  wsCli = c;
  wsCli.setNoDelay(true);
  wsCli.print("HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\n"
              "Connection: Upgrade\r\nSec-WebSocket-Accept: ");
  wsCli.print(acc);
  wsCli.print("\r\n\r\n");
  wsLast = 0;
}

void wsSendText(const char *s, size_t len) {
  if (!wsCli.connected()) return;
  uint8_t hdr[4];
  int hl;
  if (len < 126) { hdr[0] = 0x81; hdr[1] = (uint8_t)len; hl = 2; }
  else { hdr[0] = 0x81; hdr[1] = 126; hdr[2] = (uint8_t)(len >> 8); hdr[3] = (uint8_t)len; hl = 4; }
  wsCli.write(hdr, hl);
  wsCli.write((const uint8_t *)s, len);
}

void wsTick() {
  if (!wsCli.connected()) return;
  uint32_t now = millis();
  if (now - wsLast < 100) return;                    // 10 frames a second
  wsLast = now;
  Meter d;
  portENTER_CRITICAL(&meterMux);
  d = shared;
  portEXIT_CRITICAL(&meterMux);
  time_t t = time(nullptr);
  struct tm tm;
  localtime_r(&t, &tm);
  char clk[12] = "--:--:--";
  if (t > 1700000000) snprintf(clk, sizeof(clk), "%02d:%02d:%02d", tm.tm_hour, tm.tm_min, tm.tm_sec);
  char buf[512];
  int n = snprintf(buf, sizeof(buf),
                   "{\"l\":%d,\"r\":%d,\"pl\":%d,\"pr\":%d,\"ph\":%d,\"lu\":%d,\"cl\":%d,\"ball\":%d,\"b\":[",
                   (int)(uiL * 100), (int)(uiR * 100), (int)(pkL * 100), (int)(pkR * 100),
                   (int)roundf(d.corr * 100), d.lufs > -70.0f ? (int)roundf(d.lufs * 10) : -1000,
                   clipLamp ? 1 : 0, (int)ballistics);
  for (int b = 0; b < BANDS && n < (int)sizeof(buf) - 160; b++)
    n += snprintf(buf + n, sizeof(buf) - n, "%s%d", b ? "," : "", (int)(uiBand[b] * 100));
  n += snprintf(buf + n, sizeof(buf) - n, "],\"p\":[");
  for (int b = 0; b < BANDS && n < (int)sizeof(buf) - 110; b++)
    n += snprintf(buf + n, sizeof(buf) - n, "%s%d", b ? "," : "", (int)(uiPeak[b] * 100));
  snprintf(buf + n, sizeof(buf) - n, "],\"snd\":%d,\"src\":%d,\"view\":%d,\"wifi\":%d,\"clk\":\"%s\"}",
           (int)(soundAcc * 10), (int)source, (int)view, (int)wifiState, clk);
  wsSendText(buf, strlen(buf));
}

void wifiRoutes() {                                  // registered once, reused every wake
  web.on("/", handleRoot);
  web.on("/live", handleLive);
  web.on("/shot", handleShot);
  web.on("/act", handleAct);
  web.on("/scan", handleScan);
  web.on("/meter", handleMeterPage);
  web.on("/setup", handleSetup);
  web.on("/diag", handleDiag);
  web.on("/setsave", handleSetSave);
  web.on("/sampler", handleSampler);
  web.on("/update", HTTP_POST, handleUpdateDone, handleUpdateUpload);
  web.on("/update", HTTP_GET, handleUpdateForm);
  web.on("/gate", handleAutoGate);
  web.on("/wifi", handleWifiForm);
  web.on("/wifisave", handleWifiSave);
}

void wifiBegin() {                                   // start the radio without blocking the boot
  if (wifiState) return;
  radioBusy = true;                                  // hold DMA off while WiFi starts
#if ADC_DMA
  uint32_t tw = millis();                            // wait for the audio task to stop DMA
  while (dmaActive && millis() - tw < 800) delay(1);
#endif
  if (!wifiSsid.length()) loadWifi();
  wifiSince = millis();
  if (!wifiSsid.length() || !startSta()) {           // nothing saved: come up as an access point
    startAp();
    wifiState = 3;
    wifiReady();
  } else {
    wifiState = 1;
  }
}

#if OTA_ENABLE
void otaConfigure() {                                // runs before every ArduinoOTA.begin()
  ArduinoOTA.setHostname(OTA_HOST);
  if (strlen(OTA_PASS)) ArduinoOTA.setPassword(OTA_PASS);
  ArduinoOTA.onStart([]() {
    pauseDmaForFlash();
    otaActive = true;
    otaPercent = 0;
    analogWrite(TFT_BLK, BL_FULL);
    otaRefresh(0);
  });
  ArduinoOTA.onProgress([](unsigned int done, unsigned int total) {
    int pct = total ? (int)((uint64_t)done * 100 / total) : 0;
    if (pct != otaPercent) {
      otaPercent = pct;
      otaRefresh(pct);
    }
  });
  ArduinoOTA.onEnd([]() { otaRefresh(100); resumeDmaAfterFlash(); });
  ArduinoOTA.onError([](ota_error_t) { otaActive = false; resumeDmaAfterFlash(); });
}
#endif

void wifiReady() {
  web.begin();
  wsBegin();
#if OTA_ENABLE
  otaConfigure();
  ArduinoOTA.begin();
#endif
  if (wifiState == 2) {
    MDNS.begin(OTA_HOST);
    MDNS.addService("http", "tcp", 80);
    // Two literal addresses first: the first poll lands before DNS has warmed up after
    // association, and a failed poll costs a 15 s backoff. The hostname is the fallback.
    configTzTime(tzStr, "162.159.200.123", "216.239.35.0", "pool.ntp.org");
    wxPending = true;                              // fetched from wifiTick once the clock is set
    Serial.printf("STA %s  ip %s  up for %lu s\n", wifiSsid.c_str(),
                  WiFi.localIP().toString().c_str(), (unsigned long)(radioHoldMs / 1000));
  } else {
    Serial.printf("AP %s up  http://%s/wifi  pass %s\n", apName.c_str(),
                  WiFi.softAPIP().toString().c_str(), AP_PASS);
  }
  wifiLastUse = wifiSince = millis();
}

void wifiStop() {
  if (!wifiState) return;
  radioBusy = true;                                  // stopping the radio may write flash too
#if ADC_DMA
  uint32_t tw = millis();
  while (dmaActive && millis() - tw < 800) delay(1);
#endif
#if OTA_ENABLE
  ArduinoOTA.end();
#endif
  MDNS.end();
  web.stop();
  wsStop();
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  wifiState = 0;
  radioBusy = false;                                 // radio gone: DMA can run again
}

void wifiTick() {
#if DEBUG_WIFI
  uint32_t now = millis();
  if (radioOffAt && (int32_t)(now - radioOffAt) >= 0) { radioOffAt = 0; wifiStop(); return; }
  if (!radioOn) return;
  if (wifiState == 0) {
    radioBusy = false;
    if (wifiNextWake && (int32_t)(now - wifiNextWake) >= 0) { wifiNextWake = 0; wifiBegin(); }
    return;
  }
  // WiFi is up and settled: let DMA run again
  if (radioBusy && wifiState >= 2 && now - wifiSince > 1000) radioBusy = false;
  if (wifiState == 1) {
    if (WiFi.status() == WL_CONNECTED) { wifiState = 2; wifiReady(); }
    else if (now - wifiSince > WIFI_TRY_MS) {
      if (!wifiSsid.length()) { startAp(); wifiState = 3; wifiReady(); }
      else {                                       // 30 s was plenty: stop until the radio
        wifiStop();                                // is woken again by SRC, the web page
        wifiNextWake = 0;                          // or the 6 h re-time
        Serial.printf("cannot join %s, giving up\n", wifiSsid.c_str());
      }
    }
    return;
  }
  // SNTP backs off to minutes after a failed poll, and the first poll after association
  // often fails while DNS is still warming up. Nudge it until the clock has a time.
  static uint32_t timeTry = 0;
  if (wifiState == 2 && time(nullptr) < 1700000000 && now - timeTry > 4000) {
    timeTry = now;
    sntp_restart();
  }
  // Weather waits for the clock: the forecast is indexed by the local hour, and a fetch
  // before the sync reads the whole day from midnight. Retries until it lands.
  if (wxPending && wifiState == 2 && now - wxTryAt > 8000) {
    wxTryAt = now;
    if (fetchWeather()) wxPending = false;
  }
  if (otaActive) { wifiLastUse = now; return; }      // never drop the link mid-upload
  if (wifiState == 3 && WiFi.softAPgetStationNum()) wifiLastUse = now;
  uint32_t idle = wifiState == 3 ? AP_IDLE_MS : radioHoldMs;
  if (now - wifiLastUse > idle) {
    wifiStop();
    wifiNextWake = millis() + RESYNC_MS;
    Serial.printf("radio off after %lu s idle, next wake in %lu h\n",
                  (unsigned long)(idle / 1000), (unsigned long)(RESYNC_MS / 3600000));
  }
#endif
}
#endif

void setup() {
  Serial.begin(115200);
  if (!g.getBuffer()) Serial.println("framebuffer allocation failed");
  pinMode(TFT_BLK, OUTPUT);
  analogWrite(TFT_BLK, BL_FULL);
  const uint8_t inputs[] = {PIN_SRC, PIN_BAS, PIN_TRE, PIN_BAL, PIN_PUSH, ENC_A, ENC_B};
  for (uint8_t p : inputs) pinMode(p, INPUT_PULLUP);
  encPrev = (digitalRead(ENC_A) << 1) | digitalRead(ENC_B);
  attachInterrupt(digitalPinToInterrupt(ENC_A), encISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), encISR, CHANGE);

  Wire.begin(21, 22);                                // 100 kHz, safe for long bus wires; the
  delay(100);                                        // register cache keeps volume ramps short
  loadSettings();
  loadUiPrefs();
  applyTimezone();                                   // local time even before the first sync

  tft.initR(panelInitSel ? INITR_MINI160x80_PLUGIN : INITR_MINI160x80);   // ST7735S 0.96" 80x160
  tft.setSPISpeed(TFT_SPI_HZ);
  applyPanel();                                      // rotation, inversion and colour order
  tft.fillScreen(C_BG);
  g.setTextWrap(false);

#if !ADC_DMA
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);                    // default for the channels the task opens
#endif
  xTaskCreatePinnedToCore(audioTask, "audio", 8192, nullptr, 1, nullptr, 0);
  lastTouch = millis();

#if DEBUG_WIFI
  wifiRoutes();
  if (radioOn) wifiBegin(); else radioBusy = false;
#else
  radioBusy = false;
#endif

#if OTA_ENABLE
  Serial.println(radioOn ? "OTA configured when the radio starts"
                         : "radio off: OTA and web pages disabled, hold SRC to re-enable");
#endif
}

void loop() {
  handleInput();
#if DEBUG_WIFI
  wifiTick();
  if (wifiState >= 2) { web.handleClient(); wsAccept(); wsTick(); }
#endif
#if OTA_ENABLE
  if (wifiState >= 2) ArduinoOTA.handle();
  if (rebootAt && millis() > rebootAt) ESP.restart();
#endif
  uint32_t now = millis();

  // Non-blocking volume ramp
  static uint32_t lastRamp = 0;
  int target = chVol[source - 1];
  if (appliedVol != target && now - lastRamp >= 6) {
    lastRamp = now;
    appliedVol += constrain(target - appliedVol, -3, 3);
    hwDirty = true;
  }
  if (hwDirty) { applyAudio(); hwDirty = false; }

  if (persistDma) { persistDma = false; samplerReq = 1; saveUiPrefs(); }
  if (persistDmaOff) { persistDmaOff = false; saveUiPrefs(); }   // samplerReq is already 0

  // Close pop-ups / fall back to volume
  if (popup && now - lastTouch > (mode == M_VOL ? POPUP_VOL_MS : MENU_MS)) {
    popup = false;
    mode = M_VOL;
  }
  if (saveDirty && now - lastTouch > SAVE_MS) { saveSettings(); saveDirty = false; }

  // Change to #if 0 to silence the diagnostics on the Serial Monitor
#if 1
  static uint32_t lastDbg = 0, lastFrames = 0;
  if (now - lastDbg >= 1000) {
    Meter d;
    portENTER_CRITICAL(&meterMux);
    d = shared;
    portEXIT_CRITICAL(&meterMux);
    diagFps = frames - lastFrames;
    Serial.printf("fs %.0f Hz  DC L %.2f R %.2f V  swing %.2f-%.2f / %.2f-%.2f V  rms %.3f / %.3f V"
                  "  %lu fps  heap %u  i2c err %u\n", sampleRate,
                  countsToMv(d.dcL) / 1000, countsToMv(d.dcR) / 1000, d.minL, d.maxL, d.minR, d.maxR,
                  d.rmsLv, d.rmsRv, (unsigned long)(frames - lastFrames), (unsigned)ESP.getFreeHeap(),
                  (unsigned)tdaErrors);
    lastDbg = now;
    lastFrames = frames;
  }
#endif

  render();
}