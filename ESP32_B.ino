/*
  ============================================================================
  SMART WATER TANK - ESP32_B (INDOOR MAIN CONTROLLER)
  ============================================================================
  Board target : ESP32 DevKit / ESP32-WROOM-32 (or equivalent)
  Arduino core : esp32:esp32 3.3.11 (tested build target; 3.x ESP-NOW API)
  Libraries    : U8g2 (SSD1306 full framebuffer)
  Web server   : built-in WebServer (HTTP polling, JSON; no CDN/cloud)

  Responsibilities:
    * receive water level, touch states and START/STOP commands from ESP32_A
    * send sensor/status information back to ESP32_A
    * 750 L tank percentage/volume model, full-tank buzzer
    * BLUE LED (GPIO 16) glows while the level is gradually filling (a slow
      ~2 % rise over a few seconds, off again once the level holds steady).
    * RED LED (GPIO 17) has two jobs: it blinks in sync with the buzzer beeps,
      and it warns when the tank is low (slower blink as the level drops, then
      solid on at <= 5 %). The A-side level probes are no longer used.
    * HC-SR04 person detection -> Relay 1 automatic mirror light. The sensor is
      OFF by default (enable it in Admin); while it is off, Relay 1 boots ON and
      the 3 s button press locks/unlocks it as a manual light.
    * phone Mirror Light control, 3 s button manual override, Relay 2, RF
    * 0.96" I2C OLED, Wi-Fi AP "Smart Water Tank", local dashboard
    * four physical buttons: one buzzer-stop/manual-override, three RESERVED

  The dashboard HTML is embedded below in this file as DASHBOARD_HTML. Edit it
  directly in the DASHBOARD_HTML block (see README.md, section "Editing the
  dashboard").

  USER-SPECIFIC VALUES TO CHANGE (marked ">>> CHANGE"):
  1. ESP32_A_MAC = ESP32_A access-point MAC (printed by ESP32_A at boot).
  2. WIFI_CHANNEL = same channel as ESP32_A.
  3. AP_WIFI_PASSWORD = your chosen password (min 8 chars).
  4. Verify every GPIO against YOUR board before wiring.
  5. Set RELAY_ACTIVE_HIGH to match your relay module.
  6. Verify the RF remote PCB before connecting its pads (README).
  ============================================================================
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <LittleFS.h>
#include <FS.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_system.h>
#include <ArduinoOTA.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

/* ==========================================================================
   CONFIGURATION - ESP32_B
   ========================================================================== */

#define DEBUG_SERIAL 1                 // 1 = diagnostic serial output, 0 = quiet

// ESP32_A ACCESS-POINT MAC address. ESP32_A runs in AP mode, so this is the
// interface it uses for ESP-NOW. It is printed by ESP32_A at boot as
// "ESP32_A AP MAC" and is normally the A STA MAC + 1.
static const uint8_t ESP32_A_MAC[6] = {0x00, 0x70, 0x07, 0xA1, 0xDC, 0x81};

// Wi-Fi AP + ESP-NOW channel. MUST exactly match ESP32_A.ino. Default 6.
#define WIFI_CHANNEL 6
static const char AP_SSID[] = "Smart Water Tank";          // exact SSID required
static const char AP_WIFI_PASSWORD[] = "dks12345";
static const uint8_t AP_MAX_CLIENTS = 4;

// ArduinoOTA (wireless firmware upload while connected to ESP32_B AP).
// One-time USB flash of this OTA-enabled firmware is required first.
static const char OTA_HOSTNAME[] = "ESP32-WATER-B";
static const char OTA_PASSWORD[] = "dks12345";  // >>> CHANGE before deployment

// GPIO allocation (ESP32 DevKit V1 style). Verify YOUR board pinout!
#define PIN_I2C_SDA        21
#define PIN_I2C_SCL        22
#define OLED_I2C_ADDRESS   0x3C
#define OLED_WIDTH         128
#define OLED_HEIGHT        64

#define PIN_HCSR_TRIG      25
#define PIN_HCSR_ECHO      26

#define PIN_RELAY1         32   // Mirror Light
#define PIN_RELAY2         33   // Bulb
#define RELAY_ACTIVE_HIGH  false // Most 5 V opto relay boards are ACTIVE LOW

#define PIN_BUZZER         13   // drives NPN base resistor, not buzzer directly
#define BUZZER_ACTIVE_HIGH true
#define BUZZER_IS_ACTIVE   true  // TMB12A05 is an active buzzer; see README

#define PIN_BTN_BUZZER_STOP 4    // other side of button to GND; INPUT_PULLUP
#define BUTTON_ACTIVE_LOW   true

#define PIN_IND_BLUE       16   // BLUE indicator (filling glow) (NPN/MOSFET driver)
#define PIN_IND_RED        17   // RED indicator (blinks in sync with the buzzer)
#define IND_ACTIVE_HIGH    true

#define PIN_RF_START       18   // to isolated remote-button switching circuit
#define PIN_RF_STOP        19
#define RF_ACTIVE_HIGH     true

// RESERVED, intentionally unassigned physical buttons (do NOT init in code):
//   GPIO 2, GPIO 14, GPIO 23.  Assign only after reviewing boot-strap rules.

// Timing / filtering.
static const uint32_t LINK_TIMEOUT_MS        = 15000;  // tolerant window to avoid brief A-link flaps
static const uint32_t OLED_REFRESH_MS        = 250;
static const uint32_t HC_SAMPLE_PERIOD_MS    = 250;
static const uint32_t HC_ECHO_TIMEOUT_US     = 30000;
static const uint32_t HC_MIN_ECHO_US         = 100;
static const uint32_t HC_MAX_ECHO_US         = 25000;
static const float    HC_DETECT_ON_CM        = 100.0f;
static const float    HC_DETECT_OFF_CM       = 105.0f;  // hysteresis
// A person must be a bit closer than the learned background distance
// (floor/wall echo) so that a static object sitting in the beam (which the
// background absorbs) does not keep the mirror on. Kept small so a person
// anywhere inside ~1 m still triggers.
static const float    HC_NEAR_DROP_CM        = 10.0f;
static const float    HC_BASELINE_BAND_CM    = 8.0f;    // only track readings this close to the background
static const float    HC_BASELINE_ALPHA      = 0.05f;   // background tracking rate
// Noise rejection: reject sudden jumps and require a sustained approach.
static const float    HC_MIN_VALID_CM        = 12.0f;   // ignore near-zero spurious echoes
// STABILITY GATE - the main defence against the flicker that caused the mirror
// light to trigger by itself. A real object returns a SMOOTH echo: as a person
// walks in the readings change steadily in ONE direction, and once they stop
// the readings hold still. Noise/flicker instead jumps back and forth. So the
// gate counts DIRECTION REVERSALS across the recent window and only trusts a
// window that changes direction at most HC_MAX_REVERSALS times. A steady object
// gives 0 reversals and a walking person gives 0 too, while flicker gives many.
// (Using reversals rather than raw spread means a person walking in quickly -
// whose readings cover a wide range - is still trusted.)
static const uint8_t  HC_FILTER_SAMPLES      = 6;       // sliding window of recent echoes
static const uint8_t  HC_MIN_VALID_SAMPLES   = 5;       // need at least this many valid echoes
static const float    HC_REVERSAL_CM         = 4.0f;    // a direction change this big = a reversal
static const uint8_t  HC_MAX_REVERSALS       = 1;       // more reversals than this = flicker (ignored)
// Detection is IMMEDIATE: the very first trusted reading inside the on-distance
// lights the mirror. (These are kept only for the live diagnostics counters.)
static const uint8_t  HC_NEAR_RUN_SAMPLES    = 1;       // trusted near readings required
static const uint32_t HC_MIN_ON_CONFIRM_MS   = 0;       // no confirm delay
static const float    HC_CLOSE_STEP_CM       = 2.0f;    // a reading this much closer = one approach step
static const uint8_t  HC_CLOSE_STEPS         = 0;       // approach steps required
// The background is only re-learned from STABLE readings, and detection is
// disabled for a short warm-up so the first readings can settle. Together these
// stop a wrong "background" from turning the mirror on by itself.
static const uint8_t  HC_STABLE_SAMPLES      = 4;       // stable readings before the background may re-learn
static const float    HC_STABLE_STEP_CM      = 2.0f;    // "stable" = reading moves less than this
static const uint32_t HC_WARMUP_MS           = 1500;    // no detection while the background settles
static const uint8_t  HC_DEBUG_EVERY         = 2;       // serial diagnostic line every N samples
static const uint32_t HC_ON_CONFIRM_MS        = 400;
static const uint32_t HC_OFF_CONFIRM_MS       = 800;
// Once the person is gone, keep Relay 1 (mirror light) on for one more second
// before switching it off. The HC-SR04 keeps sampling the whole time.
static const uint32_t HC_OFF_DELAY_MS         = 1000;
static const float    SOUND_CM_PER_US        = 0.0343f;

static const uint32_t STATUS_TX_PERIOD_MS    = 1000;
static const uint32_t MOTOR_MAX_PRESS_MS     = 4000;
static const uint32_t BUTTON_DEBOUNCE_MS     = 50;
static const uint32_t BUTTON_LONG_PRESS_MS   = 3000;

static const float    FULL_LEVEL_PERCENT     = 95.0f; // buzzer alert threshold
static const uint8_t  FULL_CONFIRM_READINGS  = 2;
static const float    REARM_PERCENT          = 92.0f;
static const uint32_t BUZZER_ALERT_MAX_MS    = 30000;  // buzzer auto-stops after 30 s
static const uint32_t BUZZER_TEST_MS         = 5000;
static const uint32_t BUZZER_BEEP_PERIOD_MS  = 200;  // 5 beeps per second
static const uint32_t BUZZER_BEEP_ON_MS      = 80;

// Fill detection (blue LED). Uses LITRES (not %) for an immediate, real fill
// signal. The LED turns on when the litre count increases 2-3 times over a
// couple of seconds. A single drastic jump is treated as a sensor glitch and
// ignored. It turns off only after litres stop increasing for 5 s.
static const uint16_t FILL_LITRE_STEP_MIN    = 1;      // >=1 L increase counts
static const uint16_t FILL_LITRE_MAX_STEP    = 40;     // bigger 1-sample jump = glitch
static const uint8_t  FILL_LITRE_UP_NEEDED   = 2;      // 2-3 rising samples over a couple seconds
static const uint32_t FILL_LITRE_STABLE_MS   = 5000;   // off after no rise for 5 s
static const uint32_t FILL_LITRE_DEADBAND_MS = 1000;   // evaluate once per second

// Low-water RED LED warning. As the level drops the RED LED blinks faster, and
// at/below RED_SOLID_PCT it stays on continuously.
static const float    RED_WARN_25_PCT        = 25.0f;  // < 25 %: slow blink (1 s on / 0.3 s off)
static const float    RED_WARN_20_PCT        = 20.0f;  // < 20 %: faster
static const float    RED_WARN_15_PCT        = 15.0f;  // < 15 %: faster still
static const float    RED_WARN_10_PCT        = 10.0f;  // < 10 %: very fast
static const float    RED_SOLID_PCT          = 5.0f;   // <= 5 %: solid on
static const uint32_t WARN_BEEP_MS           = 120;    // one short beep when the red blink rate changes
static const uint32_t WARN_BEEP_GAP_MS       = 2000;   // minimum gap so a threshold can't re-beep repeatedly

#define B_SETTINGS_MAGIC 0x42535432UL   // "BST2"
#define B_SETTINGS_VERSION 10u         // bumped: auto motor on/off thresholds + buzzer ring time controls

// History storage limits. Samples are CSV lines in LittleFS; old lines are
// compacted automatically so the log stays bounded.
#define HISTORY_FILE "/history.csv"
#define EVENTS_FILE  "/events.csv"
#define HISTORY_MIN_INTERVAL_SEC 30u
#define HISTORY_MAX_INTERVAL_SEC 3600u
#define HISTORY_MAX_POINTS_RETURNED 1400
#define EVENTS_MAX_LINES 1200
#define HISTORY_MAX_BYTES 700000UL

// OLED field bits.
#define OLED_SHOW_PERCENT   0x01u
#define OLED_SHOW_LITRES    0x02u
#define OLED_SHOW_LINK      0x04u
#define OLED_SHOW_BOTTOM_L  0x08u
#define OLED_SHOW_STATUS    0x10u
#define OLED_SHOW_DISTANCE  0x20u

// Protocol constants (must match ESP32_A.ino).
#define PROTOCOL_VERSION 2u
#define PKT_MAGIC 0x57544131UL   // "WTA1"

#define FLAG_NO_ECHO  0x0001u
#define FLAG_RANGE    0x0002u
#define FLAG_JUMP     0x0004u
#define FLAG_STUCK    0x0008u
#define FLAG_TIMEOUT  0x0010u

enum PktType : uint8_t {
  PKT_DATA     = 1,
  PKT_STATUS   = 2,
  PKT_COMMAND  = 3,
  PKT_SETTINGS = 4
};

#define CMD_MOTOR_START 1u
#define CMD_MOTOR_STOP  2u
#define CMD_REBOOT_A    3u

#define STATUS_RELAY1       0x0001u
#define STATUS_RELAY2       0x0002u
#define STATUS_BUZZER       0x0004u
#define STATUS_MOTOR_START  0x0008u
#define STATUS_MOTOR_STOP   0x0010u
#define STATUS_PERSON       0x0020u
#define STATUS_WATER_ONLINE 0x0040u

struct __attribute__((packed)) WaterPacket {
  uint32_t magic;
  uint8_t  version;
  uint8_t  type;
  uint16_t flags;
  uint32_t seq;
  uint32_t uptimeMs;
  float    distanceCm;
  float    percent;
  uint16_t litres;
  uint8_t  valid;
  uint8_t  filling;
  uint8_t  draining;
  uint8_t  validEchoes;
  uint8_t  timeoutEchoes;
  uint8_t  resetReason;
  uint8_t  reserved;
  uint32_t settingsRevision;
  uint16_t crc;
};

// ESP32_A protocol v1 packet (legacy A firmware without runtime settings).
// B still accepts it so a B-only update keeps the existing tank sensor online.
struct __attribute__((packed)) WaterPacketV1 {
  uint32_t magic;
  uint8_t  version;
  uint8_t  type;
  uint16_t flags;
  uint32_t seq;
  uint32_t uptimeMs;
  float    distanceCm;
  float    percent;
  uint16_t litres;
  uint8_t  valid;
  uint8_t  filling;
  uint8_t  draining;
  uint8_t  reserved;
  uint16_t crc;
};

struct __attribute__((packed)) StatusPacket {
  uint32_t magic;
  uint8_t  version;
  uint8_t  type;
  uint16_t flags;
  uint32_t seq;
  uint32_t uptimeMs;
  uint32_t ackSeq;
  float    hcDistanceCm;
  float    waterPercent;
  float    waterDistanceCm;
  uint8_t  hcValid;
  uint8_t  reserved[3];
  uint16_t crc;
};

struct __attribute__((packed)) CommandPacket {
  uint32_t magic;
  uint8_t  version;
  uint8_t  type;
  uint8_t  command;
  uint8_t  pressed;
  uint32_t seq;
  uint32_t uptimeMs;
  uint8_t  reserved[4];
  uint16_t crc;
};

struct __attribute__((packed)) SettingsPacket {
  uint32_t magic;
  uint8_t  version;
  uint8_t  type;
  uint16_t reserved0;
  uint32_t revision;
  float    fullDistanceCm;
  float    emptyDistanceCm;
  float    emptyDeadbandCm;
  float    tankCapacityL;
  float    sensorMinCm;
  float    sensorMaxCm;
  float    smoothAlpha;
  float    jumpLimitCm;
  uint32_t stuckTimeoutMs;
  uint16_t measurePeriodMs;
  uint16_t sampleSpacingMs;
  uint8_t  jumpConfirm;
  uint8_t  samplesPerCycle;
  uint8_t  reserved[2];
  uint16_t crc;
};

struct __attribute__((packed)) AppSettings {
  uint32_t magic;
  uint16_t version;
  uint16_t reserved0;
  uint32_t revision;
  // Water sensor configuration forwarded to ESP32_A.
  uint32_t aRevision;
  float    fullDistanceCm;
  float    emptyDistanceCm;
  float    emptyDeadbandCm;
  float    tankCapacityL;
  float    sensorMinCm;
  float    sensorMaxCm;
  float    smoothAlpha;
  float    jumpLimitCm;
  uint32_t stuckTimeoutMs;
  uint16_t measurePeriodMs;
  uint16_t sampleSpacingMs;
  uint8_t  jumpConfirm;
  uint8_t  samplesPerCycle;
  uint8_t  reserved1[2];
  // Mirror sensor.
  uint8_t  mirrorEnabled;
  float    mirrorOnCm;
  float    mirrorOffCm;
  uint16_t mirrorOnConfirmMs;
  uint16_t mirrorOffConfirmMs;
  uint16_t mirrorInvalidHoldoffMs;
  uint16_t mirrorMaxOnMinutes;
  // Buzzer.
  uint8_t  buzzerEnabled;
  uint8_t  buzzerIntensity;
  uint8_t  buzzerConfirmReadings;
  uint8_t  reserved2;
  float    buzzerFullPercent;
  float    buzzerRearmPercent;
  uint32_t buzzerDurationMs;
  uint16_t buzzerBeepPeriodMs;
  uint16_t buzzerBeepOnMs;
  uint16_t reserved3;
  // OLED.
  uint8_t  oledShow;
  uint8_t  oledPercentSize;
  uint8_t  oledLitresSize;
  uint8_t  oledBottomSize;
  uint8_t  oledContrast;
  uint8_t  oledInvert;
  uint8_t  reserved4[2];
  // History / admin.
  uint16_t historyIntervalSec;
  uint8_t  historyRetentionDays;
  uint8_t  historyEnabled;
  char     reservedAdminPass[8];  // legacy NVS slot, passcode disabled
  uint16_t reservedAdminSession;
  uint16_t reserved5;
  // Automatic motor control (RF ON/OFF).
  uint8_t  autoOnEnabled;
  uint8_t  autoOffEnabled;
  uint8_t  reserved6[2];
  float    autoOnPercent;      // auto-press ON when level <= this
  float    autoOffPercent;     // auto-press OFF when level >= this (only if ESP32 auto-started)
  uint32_t autoOnRetryMs;      // retry ON every this many ms until litres rise
};

static_assert(sizeof(WaterPacket) == 39, "WaterPacket size must match ESP32_A");
static_assert(sizeof(WaterPacketV1) == 32, "WaterPacketV1 size must match legacy ESP32_A");
static_assert(sizeof(SettingsPacket) == 58, "SettingsPacket size must match ESP32_A");

/* ==========================================================================
   DEBUG
   ========================================================================== */

#if DEBUG_SERIAL
  #define DBG(...) Serial.printf(__VA_ARGS__)
  #define DBGLN(x) Serial.println(x)
#else
  #define DBG(...) do {} while (0)
  #define DBGLN(x) do {} while (0)
#endif

/* ==========================================================================
   EMBEDDED DASHBOARD (served from this file; no separate index.html)
   ========================================================================== */

static const char DASHBOARD_HTML[] PROGMEM = R"WTDASH(<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no, viewport-fit=cover">
<meta name="theme-color" content="#eef8f2">
<title>Smart Water Tank</title>
<style>
:root{--ink:#10243d;--muted:#66778e;--line:#dce6ef;--green:#0e9a63;--red:#df3c4f;--blue:#128fd1}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
html,body{margin:0;width:100%;min-height:100%}
body{font-family:Inter,system-ui,-apple-system,"Segoe UI",Arial,sans-serif;color:var(--ink);touch-action:manipulation;background:linear-gradient(155deg,#fbfefd 0%,#f0f7fb 55%,#e9f1f8 100%);overflow-x:hidden}
button{font:inherit}
.app{width:min(100%,700px);min-height:100dvh;margin:auto;padding:10px 12px calc(12px + env(safe-area-inset-bottom));display:flex;flex-direction:column;gap:10px}
header{display:flex;align-items:center;justify-content:space-between;gap:8px;flex:none}
.brand{display:flex;align-items:center;gap:10px;min-width:0}
.logo{width:52px;height:52px;flex:none;border-radius:16px;background:#e8f7ef;border:1px solid #c7e7d5;display:grid;place-items:center;overflow:hidden}
.logo img{width:100%;height:100%;object-fit:contain;display:block}
.brand-title{font-size:24px;font-weight:900;letter-spacing:-.8px;line-height:1.05}
.credit{font-size:13px;color:var(--muted);font-weight:900}
.connection{display:flex;align-items:center;gap:7px;padding:8px 12px;border-radius:20px;background:#e8f8ee;border:1px solid #b8e3c8;color:#087c4a;font-size:11px;font-weight:900}
.connection.offline{background:#fff1f3;border-color:#efc0c7;color:#c52c40}
.hc-link{padding:8px 12px;border-radius:20px;background:#eef2ff;border:1px solid #c7d2fe;color:#3730a3;font-size:11px;font-weight:900;text-decoration:none;white-space:nowrap}
.head-right{display:flex;align-items:center;gap:6px;flex-wrap:wrap;justify-content:flex-end}
.admin-capsule{padding:8px 12px;border-radius:20px;background:#fff4e6;border:1px solid #f6d5a8;color:#9a5b06;font-size:11px;font-weight:900;letter-spacing:.5px;cursor:pointer;white-space:nowrap}
.admin-capsule[aria-pressed="true"]{background:#f6a723;border-color:#d98a00;color:#fff}
.admin-overlay{position:fixed;inset:0;background:rgba(12,24,40,.55);backdrop-filter:blur(3px);display:none;z-index:60;padding:14px;overflow:auto}
.admin-overlay.open{display:block}
.admin-panel{width:min(100%,560px);margin:0 auto;background:#fff;border:1px solid var(--line);border-radius:20px;overflow:hidden;box-shadow:0 18px 50px rgba(10,30,60,.3)}
.admin-head{display:flex;align-items:center;justify-content:space-between;padding:12px 14px;border-bottom:1px solid var(--line);background:#f7fbff}
.admin-title{font-size:16px;font-weight:900;letter-spacing:.4px}
.admin-close{border:none;background:#eef2f7;border-radius:10px;width:34px;height:34px;font-size:15px;font-weight:900;color:#4a5c72;cursor:pointer}
.admin-body{padding:12px 14px;display:flex;flex-direction:column;gap:14px;max-height:70vh;overflow:auto}
.adm-sec{border:1px solid var(--line);border-radius:14px;padding:10px 12px}
.adm-sec h3{margin:0 0 4px;font-size:13px;letter-spacing:.6px;text-transform:uppercase;color:#3b4d63}
.adm-note{margin:0 0 8px;font-size:11px;color:var(--muted);font-weight:700}
.adm-row{display:flex;align-items:center;justify-content:space-between;gap:10px;padding:6px 0;border-top:1px dashed #e6edf4}
.adm-row:first-of-type{border-top:none}
.adm-row>label{font-size:13px;font-weight:800;color:#26374c}
.stepper{display:flex;align-items:center;gap:8px}
.stepper button{width:32px;height:32px;border-radius:9px;border:1px solid #cfd9e4;background:#f4f8fb;font-size:17px;font-weight:900;color:#33475e;cursor:pointer;line-height:1}
.stepper button:active{transform:scale(.95)}
.stepper .val{min-width:58px;text-align:center;font-size:14px;font-weight:900;color:#1c2f45}
.adm-toggle{width:58px;height:32px;border:1px solid #b9c7d5;background:#d8e0e8;border-radius:20px;padding:3px;cursor:pointer}
.adm-toggle:after{content:"";display:block;width:24px;height:24px;border-radius:50%;background:#fff;transition:.16s}
.adm-toggle.on{background:#19b66f;border-color:#0b8a59}
.adm-toggle.on:after{transform:translateX(26px)}
.adm-btn{border:1px solid #cfd9e4;background:#f4f8fb;color:#33475e;border-radius:10px;padding:9px 12px;font-size:12px;font-weight:900;cursor:pointer}
.adm-btn.primary{background:#1697d8;border-color:#0b6a9e;color:#fff}
.adm-foot{display:flex;align-items:center;justify-content:space-between;gap:10px;padding:10px 14px;border-top:1px solid var(--line);background:#f7fbff}
.adm-hint{font-size:11px;font-weight:800;color:var(--muted)}
.adm-hint.ok{color:#0e9a63}
.adm-hint.err{color:#df3c4f}
.dot{width:9px;height:9px;border-radius:50%;background:#16a66a}
.offline .dot{background:#df3c4f}
.card{background:#fff;border:1px solid var(--line);border-radius:20px}
.tank{padding:12px 14px}
.card-head{display:flex;align-items:center;justify-content:space-between;margin-bottom:6px}
.eyebrow{font-size:11px;font-weight:900;letter-spacing:1px;color:#687b91;text-transform:uppercase}
.live{font-size:10px;color:var(--green);font-weight:900}
.water-row{display:flex;align-items:flex-end;justify-content:space-between;gap:8px}
.percent{font-size:72px;font-weight:950;letter-spacing:-3px;line-height:.85;color:#0d2440}
.percent small{font-size:.38em;color:#65778c;margin-left:2px}
.volume{text-align:right}
.volume strong{font-size:42px;font-weight:950;display:block;letter-spacing:-2px;line-height:.9}
.volume span{font-size:12px;color:var(--muted);font-weight:800}
.bar-wrap{height:12px;border-radius:12px;background:#e8eef4;border:1px solid #d5e0ea;overflow:hidden;margin:10px 0 6px}
.bar{height:100%;width:0%;border-radius:12px;background:linear-gradient(90deg,#0c86c9,#22b8b0 55%,#53d68f);transition:width .3s}
.scale{display:flex;justify-content:space-between;color:#788a9d;font-size:9px;font-weight:800}
.tank-bottom{display:flex;align-items:center;justify-content:space-between;gap:8px;margin-top:8px;min-height:28px}
.touch-capsules{display:flex;gap:6px;flex-wrap:wrap}
.capsule{font-size:10px;font-weight:900;letter-spacing:.6px;border-radius:999px;padding:6px 10px;border:1px solid #dbe3eb;background:#f3f7fa;color:#65768a}
.capsule.hidden{display:none}
.capsule.filling.active{color:#fff;border-color:#2eb7f0;background:#1697d8}
.capsule.stable{color:#087c4a;border-color:#b9e6cd;background:#e9f9f0}
.capsule.stable.offline{color:#bd2d40;border-color:#efbdc4;background:#fff0f2}
.capsule.lowwater{color:#fff;border-color:#b82338;background:#e04658}
.capsule.lowwater.dim{opacity:.18}
.capsule.filling.active.dim{opacity:.18}
.distance{font-size:10px;color:#6f8195;font-weight:700;text-align:right}
.controls{flex:1 0 auto;display:grid;grid-template-columns:1.3fr 1fr;gap:10px;align-items:stretch}
.motor-card{padding:10px;display:flex;flex-direction:column;align-items:center}
.motor-title{text-align:center;margin-bottom:6px}
.motor-buttons{display:flex;flex:1;width:100%;flex-direction:column;align-items:center;justify-content:center;gap:12px}
.motor-unit{display:flex;flex-direction:column;align-items:center;gap:6px}
.motor-btn{width:120px;height:120px;max-width:100%;aspect-ratio:1;border:none;border-radius:50%;display:grid;place-items:center;cursor:pointer;color:#fff}
.motor-btn svg{width:44%;height:44%}
.motor-btn.start{background:#11a86a}
.motor-btn.stop{background:#e04658}
.motor-btn:active,.motor-btn.held{transform:scale(.97);filter:brightness(.96)}
.motor-caption{font-size:15px;font-weight:900;letter-spacing:1px;color:#1e314a}
.led-tests{display:flex;gap:8px;width:100%;justify-content:center;margin-top:10px}
.led-test{flex:1 1 0;max-width:104px;border:2px solid #c4d0dd;background:#eef3f8;color:#465a71;border-radius:999px;padding:9px 8px;font-size:11px;font-weight:900;letter-spacing:.6px;cursor:pointer;transition:background .15s,border-color .15s,color .15s,box-shadow .15s,transform .1s}
.led-test:active{transform:scale(.96)}
.led-test.red.on{background:#e04658;border-color:#a82336;color:#fff;box-shadow:0 0 12px rgba(224,70,88,.55)}
.led-test.blue.on{background:#1697d8;border-color:#0b6a9e;color:#fff;box-shadow:0 0 12px rgba(22,151,216,.55)}
.side-card{padding:8px;display:flex;flex-direction:column;gap:8px}
.control-tile{flex:1;border:1px solid #e0e8f0;background:#f9fbfd;border-radius:16px;padding:8px;display:flex;flex-direction:column;align-items:center;justify-content:center;gap:6px;text-align:center}
.control-tile.light-on{background:#fff7d8;border-color:#efd16f}
.control-tile.bulb-on{background:#eaf7ff;border-color:#9ed4f4}
.control-name{font-size:15px;font-weight:900}
.control-state{font-size:11px;color:#78889b;font-weight:800}
.timer{font-size:10px;color:#5d7088;font-weight:800;min-height:12px}
.toggle{width:78px;height:44px;border:1px solid #b9c7d5;background:#d8e0e8;border-radius:30px;padding:4px;cursor:pointer}
.toggle:after{content:"";display:block;width:34px;height:34px;border-radius:50%;background:#fff;transition:.18s}
.toggle.on{background:#19b66f;border-color:#0b8a59}
.toggle.on:after{transform:translateX(32px)}
.buzzer-actions{display:flex;flex-direction:column;gap:6px;width:100%;align-items:center}
.buzzer-btn{width:min(100%,180px);border:none;color:#fff;border-radius:12px;padding:10px 8px;font-size:12px;font-weight:900;cursor:pointer}
.buzzer-btn.test{background:#16b978}
.buzzer-btn.stop{background:#dd2f46}
footer{flex:none;margin-top:auto;text-align:center;font-size:10px;color:#4e6178;font-weight:800;padding:6px 0 2px;line-height:1.3}
@media(max-width:430px){.app{padding:8px 8px calc(10px + env(safe-area-inset-bottom));gap:8px}.brand-title{font-size:20px}.credit{font-size:9px}.connection{padding:6px 10px;font-size:10px}.hc-link,.admin-capsule{padding:6px 9px;font-size:10px}.head-right{gap:4px}.tank{padding:10px}.percent{font-size:56px}.volume strong{font-size:34px}.motor-btn{width:100px;height:100px}.controls{grid-template-columns:1.2fr 1fr;gap:8px}.side-card{padding:6px;gap:6px}.control-tile{padding:6px 4px;gap:4px}.control-name{font-size:13px}.toggle{width:70px;height:40px}.toggle:after{width:30px;height:30px}.toggle.on:after{transform:translateX(28px)}.buzzer-btn{font-size:11px;padding:9px 6px}footer{font-size:9px}.led-test{font-size:10px;padding:7px 5px;letter-spacing:.4px}}
@media(max-height:700px){.app{gap:8px}.motor-buttons{gap:8px}.motor-btn{width:104px;height:104px}.percent{font-size:60px}.volume strong{font-size:36px}}
</style>
</head>
<body>
<main class="app">
<header>
 <div class="brand">
  <div class="logo" aria-hidden="true"><img src="data:image/png;base64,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" width="200" height="200" alt=""></div>
  <div><div class="brand-title">Smart Water Tank</div><div class="credit">Dinesh Kumar Sharma</div></div>
 </div>
 <div class="head-right">
  <a class="hc-link" href="/hc" title="Live HC-SR04 sensor data">HC-SR04 &#8599;</a>
  <button class="admin-capsule" id="adminBtn" aria-pressed="false">ADMIN</button>
  <div class="connection offline" id="connection"><span class="dot"></span><span id="connectionText">OFFLINE</span></div>
 </div>
</header>
<section class="card tank" id="tankCard">
 <div class="card-head"><span class="eyebrow">Tank level</span><span class="live" id="liveTag">LIVE</span></div>
 <div class="water-row">
  <div class="percent" id="percent">--<small>%</small></div>
  <div class="volume"><strong id="litres">-- L</strong><span id="capacityLabel">OF 750 L</span></div>
 </div>
 <div class="bar-wrap"><div class="bar" id="bar"></div></div>
 <div class="scale"><span>0 L · EMPTY</span><span id="scaleFull">750 L · FULL</span></div>
 <div class="tank-bottom">
  <div class="touch-capsules">
   <span class="capsule filling hidden" id="fillCapsule">FILLING</span>
   <span class="capsule stable" id="stableCapsule">STABLE</span>
   <span class="capsule lowwater hidden" id="lowWaterCapsule">LOW WATER</span>
  </div>
  <span class="distance" id="distance">Sensor distance: —</span>
 </div>
</section>
<section class="controls">
 <section class="card motor-card">
  <div class="motor-title"><span class="eyebrow">Motor control · RF remote</span><div class="control-state" id="motorStatus">REMOTE IDLE</div></div>
  <div class="motor-buttons">
   <div class="motor-unit">
    <button class="motor-btn start" id="motorStart" aria-pressed="false"><svg viewBox="0 0 48 48" fill="none" stroke="currentColor" stroke-width="4.5" stroke-linecap="round"><path d="M24 5v20"/><path d="M12.5 12.5a18 18 0 1 0 23 0"/></svg></button>
    <div class="motor-caption">START</div>
   </div>
   <div class="motor-unit">
    <button class="motor-btn stop" id="motorStop" aria-pressed="false"><svg viewBox="0 0 48 48" fill="none" stroke="currentColor" stroke-width="4.5" stroke-linecap="round"><path d="M24 5v20"/><path d="M12.5 12.5a18 18 0 1 0 23 0"/></svg></button>
    <div class="motor-caption">STOP</div>
   </div>
  </div>
  <div class="led-tests">
   <button class="led-test red" id="ledTestRed" aria-pressed="false">RED LED</button>
   <button class="led-test blue" id="ledTestBlue" aria-pressed="false">BLUE LED</button>
  </div>
 </section>
 <section class="card side-card">
  <div class="control-tile" id="mirrorTile">
   <div class="control-name">Mirror Light</div>
   <button class="toggle" id="relay1" aria-pressed="false"></button>
   <div class="control-state" id="r1state">OFF</div>
   <div class="timer" id="mirrorInfo">—</div>
  </div>
  <div class="control-tile" id="bulbTile">
   <div class="control-name">Bulb</div>
   <button class="toggle" id="relay2" aria-pressed="false"></button>
   <div class="control-state" id="r2state">OFF</div>
  </div>
  <div class="control-tile">
   <div class="control-name">Buzzer</div>
   <div class="buzzer-actions">
    <button class="buzzer-btn test" id="buzzerTest">TEST BUZZER (5s)</button>
    <button class="buzzer-btn stop" id="buzzerStop">STOP BUZZER</button>
   </div>
   <div class="control-state" id="buzzerState">READY</div>
  </div>
 </section>
</section>
<footer>SMART WATER TANK · LOCAL ESP32 DASHBOARD</footer>
</main>
<div class="admin-overlay" id="adminOverlay" aria-hidden="true">
 <div class="admin-panel" role="dialog" aria-modal="true" aria-label="Admin settings">
  <div class="admin-head">
   <div class="admin-title">Admin · Settings</div>
   <button class="admin-close" id="adminClose" aria-label="Close">&#10005;</button>
  </div>
  <div class="admin-body" id="adminBody"></div>
  <div class="admin-foot">
   <span class="adm-hint" id="adminHint">Changes apply live.</span>
   <button class="adm-btn primary" id="adminReload">Reload</button>
  </div>
 </div>
</div>
<script>
(function(){
'use strict';
const $=id=>document.getElementById(id);
const tankCard=$('tankCard'), connection=$('connection'), connectionText=$('connectionText');
const percentEl=$('percent'), litresEl=$('litres'), barEl=$('bar'), distanceEl=$('distance');
const fillCapsule=$('fillCapsule'), stableCapsule=$('stableCapsule'), lowWaterCapsule=$('lowWaterCapsule');
const motorStatusEl=$('motorStatus');
const relay1Btn=$('relay1'), relay2Btn=$('relay2'), mirrorTile=$('mirrorTile'), bulbTile=$('bulbTile');
const r1state=$('r1state'), r2state=$('r2state'), mirrorInfo=$('mirrorInfo'), buzzerStateEl=$('buzzerState');
const startBtn=$('motorStart'), stopBtn=$('motorStop');
const ledRedBtn=$('ledTestRed'), ledBlueBtn=$('ledTestBlue');

const POLL_MS=700, POLL_TIMEOUT_MS=2500;
let current={relay1:false,relay2:false,buzzerState:'READY',buzzerActive:false,buzzerTest:false,buzzerTestRemainingMs:0,linkOnline:false,online:false,percent:null,litres:null,distance:null,filling:false,personDetected:false,mirrorOverride:false,autoBlocked:false,hcsr04Distance:null,hcsr04RawCm:null,mirrorBackgroundCm:null,mirrorApproach:false,mirrorNear:false,mirrorWarmup:false,mirrorClosingSteps:0,mirrorNearRun:0,motorStart:false,motorStop:false,motorStartRemainingMs:0,motorStopRemainingMs:0,indBlueTest:false,indRedTest:false,redWarn:false,redSolid:false,redWarnOnMs:0,redWarnOffMs:0,redWarnPhaseMs:0,indBlueOn:false,indRedOn:false,capacityL:750};
let reachable=false, failures=0, inFlight=false, pollTimer=null;
let mirrorBusy=false, bulbBusy=false, buzzerBusy=false, ledBlueBusy=false, ledRedBusy=false;
const motor={start:{btn:startBtn,held:false,pointerId:null},stop:{btn:stopBtn,held:false,pointerId:null}};

// Capsule blink state, kept in step with the ESP32_B LED timing. The device
// sends the current phase (redWarnPhaseMs) on every poll, so the browser can run
// the blink locally between polls and stay in sync with the physical LED.
let ledBlink={red:{active:false,onMs:0,offMs:0,base:0,t0:0}};
function ledBlinkTick(){
 const b=ledBlink.red;
 if(!b.active) return;
 const period=b.onMs+b.offMs;
 if(period<=0) return;
 const elapsed=b.base+(performance.now()-b.t0);
 lowWaterCapsule.classList.toggle('dim',(elapsed%period)>=b.onMs);
}
setInterval(ledBlinkTick,33);

function clamp(v,lo,hi){return Math.max(lo,Math.min(hi,v));}
function num(v){return (typeof v==='number'&&isFinite(v))?v:null;}

function render(s){
 if(!s||typeof s!=='object') return;
 current=s;
 const bOk=true; // render called only when we have B response/state
 const linkOk=(s.linkOnline===true);
 const waterOk=(s.online===true);
 connection.classList.toggle('offline',false);
 connectionText.textContent=linkOk?'ONLINE':'B ONLINE · A LINK DOWN';

 const cap=num(s.capacityL); if(cap&&cap>0){$('capacityLabel').textContent='OF '+Math.round(cap)+' L'; $('scaleFull').textContent=Math.round(cap)+' L · FULL';}
 const pct=num(s.percent);
 const hasWater=(linkOk && pct!==null);
 const shownPct=hasWater?clamp(pct,0,100):null;
 tankCard.classList.toggle('stale',!waterOk && linkOk);
 if(hasWater){
  percentEl.innerHTML=Math.round(shownPct)+'<small>%</small>';
  const litres=num(s.litres);
  litresEl.textContent=Math.round(litres!==null?litres:shownPct*(cap||750)/100)+' L';
  barEl.style.width=shownPct.toFixed(1)+'%';
  const dist=num(s.distance);
  distanceEl.textContent=(dist!==null?('Sensor distance: '+dist.toFixed(1)+' cm'):'Sensor distance: —')+(waterOk?'':' · STALE');
 }else{
  percentEl.innerHTML='--<small>%</small>';
  litresEl.textContent='-- L';
  barEl.style.width='0%';
  distanceEl.textContent=linkOk?'Waiting for valid water data…':'ESP-NOW link to ESP32_A unavailable';
 }

 // Capsules mirror the indicator LEDs. BLUE is steady (filling); the RED
 // low-water capsule blinks in sync with the LED using the device's timing.
 const blueOn=(s.indBlueOn===true)||(s.filling===true);
 fillCapsule.classList.toggle('hidden',!blueOn); fillCapsule.classList.toggle('active',blueOn);
 const redWarn=(s.redWarn===true), redSolid=(s.redSolid===true);
 lowWaterCapsule.classList.toggle('hidden',!redWarn);
 lowWaterCapsule.textContent=redSolid?'TANK EMPTY':'LOW WATER';
 if(redWarn&&!redSolid){
  ledBlink.red={active:true,onMs:Number(s.redWarnOnMs)||0,offMs:Number(s.redWarnOffMs)||0,base:Number(s.redWarnPhaseMs)||0,t0:performance.now()};
 }else{
  ledBlink.red.active=false;
  lowWaterCapsule.classList.remove('dim');
 }
 stableCapsule.classList.toggle('hidden',blueOn||redWarn);
 stableCapsule.classList.toggle('offline',!linkOk);
 stableCapsule.textContent=linkOk?'STABLE':'NO A LINK';

 // Local B controls always live
 const mirrorOn=(s.relay1===true);
 relay1Btn.classList.toggle('on',mirrorOn); relay1Btn.setAttribute('aria-pressed',mirrorOn?'true':'false'); mirrorTile.classList.toggle('light-on',mirrorOn);
 r1state.textContent=mirrorOn?'ON':'OFF';
 const sensorOn=(s.mirrorEnabled!==false);
 const hc=num(s.hcsr04Distance);
 let info=sensorOn?((s.mirrorOverride===true)?'MANUAL OVERRIDE':(s.autoBlocked===true?'AUTO BLOCKED':(s.personDetected===true?'AUTO · PERSON':'AUTO · CLEAR'))):(mirrorOn?'SENSOR OFF · LOCKED ON':'SENSOR OFF');
 if(sensorOn){
  if(hc!==null) info+=' · '+hc.toFixed(0)+' cm';
  const bg=num(s.mirrorBackgroundCm);
  if(bg!==null) info+=' · bg '+bg.toFixed(0);
  const raw=num(s.hcsr04RawCm);
  if(raw!==null) info+=' · raw '+raw.toFixed(0);
  const sp=num(s.hcsr04SpreadCm);
  if(sp!==null) info+=' · sp '+sp.toFixed(1);
  const rv=num(s.hcsr04Reversals);
  if(rv!==null) info+=' · rev '+rv;
  info+=' · '+(s.hcsr04Stable===true?'STBL':'unstable');
  info+=' · ap '+(s.mirrorApproach?'1':'0')+' near '+(s.mirrorNear?'1':'0')+' steps '+(s.mirrorClosingSteps!=null?s.mirrorClosingSteps:'-')+' run '+(s.mirrorNearRun!=null?s.mirrorNearRun:'-');
  if(s.mirrorWarmup===true) info+=' · WARM-UP';
 }else{
  info+=' · 3 s button locks/unlocks';
 }
 if(!linkOk) info+=' · A LINK DOWN';
 mirrorInfo.textContent=info;

 const bulbOn=(s.relay2===true);
 relay2Btn.classList.toggle('on',bulbOn); relay2Btn.setAttribute('aria-pressed',bulbOn?'true':'false'); bulbTile.classList.toggle('bulb-on',bulbOn);
 r2state.textContent=bulbOn?'ON':'OFF';

 const blueTest=(s.indBlueTest===true), redTest=(s.indRedTest===true);
 ledBlueBtn.classList.toggle('on',blueTest); ledBlueBtn.setAttribute('aria-pressed',blueTest?'true':'false');
 ledRedBtn.classList.toggle('on',redTest); ledRedBtn.setAttribute('aria-pressed',redTest?'true':'false');

 const bstate=String(s.buzzerState||'READY').toUpperCase();
 if(s.buzzerTest===true || bstate==='TESTING'){
  const rem=Number(s.buzzerTestRemainingMs)||0;
  buzzerStateEl.textContent='TESTING'+(rem>0?' · '+Math.ceil(rem/1000)+'s':'');
 }else if(s.buzzerActive===true || bstate==='ALERTING'){
  buzzerStateEl.textContent='ALERTING';
 }else{
  buzzerStateEl.textContent=bstate;
 }

 const ms=!!s.motorStart, mp=!!s.motorStop;
 startBtn.setAttribute('aria-pressed',ms?'true':'false'); stopBtn.setAttribute('aria-pressed',mp?'true':'false');
 if(ms) motorStatusEl.textContent='START PRESSED'; else if(mp) motorStatusEl.textContent='STOP PRESSED'; else motorStatusEl.textContent=linkOk?'REMOTE IDLE':'A LINK DOWN · LOCAL RF OK';
}

function renderUnreachable(){
 reachable=false;
 ledBlink.red.active=false;
 connection.classList.add('offline');
 connectionText.textContent='ESP32_B unreachable';
 // keep last known local states visible but mark unreachable
 if(current){
  render(Object.assign({},current,{linkOnline:false,online:false,indBlueOn:false,redWarn:false,redSolid:false}));
  connection.classList.add('offline');
  connectionText.textContent='ESP32_B unreachable';
 }
}

async function sendCommand(path,body){
 const ctrl=new AbortController(); const to=setTimeout(()=>ctrl.abort(),3500);
 try{
  const r=await fetch(path,{method:'POST',cache:'no-store',headers:{'Content-Type':'application/json'},body:JSON.stringify(body||{}),signal:ctrl.signal});
  if(!r.ok) throw new Error('HTTP '+r.status);
  const s=await r.json(); if(s&&s.error) throw new Error(s.error);
  reachable=true; failures=0; render(s); return true;
 }catch(e){ return false; }
 finally{ clearTimeout(to); }
}

function schedulePoll(){ clearTimeout(pollTimer); if(document.hidden) return; pollTimer=setTimeout(pollState, reachable?POLL_MS:Math.min(1000+failures*400,4000)); }
async function pollState(){
 if(inFlight) return; inFlight=true;
 const ctrl=new AbortController(); const to=setTimeout(()=>ctrl.abort(),POLL_TIMEOUT_MS);
 try{
  const r=await fetch('/api/state',{cache:'no-store',signal:ctrl.signal});
  if(!r.ok) throw new Error('HTTP '+r.status);
  const s=await r.json(); reachable=true; failures=0; render(s);
 }catch(e){ failures++; renderUnreachable(); }
 finally{ clearTimeout(to); inFlight=false; schedulePoll(); }
}

function pressMotor(name){ const m=motor[name]; if(!m||m.held) return; m.held=true; m.btn.classList.add('held'); sendCommand('/api/motor',{button:name,pressed:true}); }
function releaseMotor(name){ const m=motor[name]; if(!m||!m.held) return; m.held=false; m.pointerId=null; m.btn.classList.remove('held'); sendCommand('/api/motor',{button:name,pressed:false}); }
function beaconRelease(name){ const m=motor[name]; if(!m||!m.held) return; m.held=false; m.pointerId=null; m.btn.classList.remove('held'); const body=JSON.stringify({button:name,pressed:false}); try{ if(navigator.sendBeacon) navigator.sendBeacon('/api/motor',new Blob([body],{type:'application/json'})); else fetch('/api/motor',{method:'POST',headers:{'Content-Type':'application/json'},body,keepalive:true}); }catch(e){} }
function releaseAllMotors(beacon){ if(beacon){beaconRelease('start');beaconRelease('stop');} else {releaseMotor('start');releaseMotor('stop');} }
function bindMomentary(name){
 const m=motor[name];
 m.btn.addEventListener('pointerdown',e=>{ if(e.pointerType==='mouse'&&e.button!==0) return; e.preventDefault(); if(m.held) return; m.pointerId=e.pointerId; try{m.btn.setPointerCapture(e.pointerId);}catch(err){} pressMotor(name); });
 const end=e=>{ if(e&&m.pointerId!==null&&e.pointerId!==m.pointerId) return; try{ if(e&&m.btn.releasePointerCapture) m.btn.releasePointerCapture(e.pointerId);}catch(err){} releaseMotor(name); };
 ['pointerup','pointercancel','lostpointercapture','pointerleave'].forEach(ev=>m.btn.addEventListener(ev,end));
 m.btn.addEventListener('keydown',e=>{ if((e.key===' '||e.key==='Enter')&&!e.repeat){e.preventDefault();pressMotor(name);} });
 m.btn.addEventListener('keyup',e=>{ if(e.key===' '||e.key==='Enter'){e.preventDefault();releaseMotor(name);} });
 m.btn.addEventListener('blur',()=>releaseMotor(name));
 m.btn.addEventListener('contextmenu',e=>e.preventDefault());
}
bindMomentary('start'); bindMomentary('stop');
window.addEventListener('blur',()=>releaseAllMotors(true));
window.addEventListener('pagehide',()=>releaseAllMotors(true));
document.addEventListener('visibilitychange',()=>{ if(document.hidden){releaseAllMotors(true); clearTimeout(pollTimer);} else {clearTimeout(pollTimer); pollState();} });

relay1Btn.addEventListener('click',async()=>{ if(mirrorBusy) return; mirrorBusy=true; try{ await sendCommand('/api/mirror-light',{on:!(current&&current.relay1===true)}); }finally{ mirrorBusy=false; } });
relay2Btn.addEventListener('click',async()=>{ if(bulbBusy) return; bulbBusy=true; try{ await sendCommand('/api/bulb',{on:!(current&&current.relay2===true)}); }finally{ bulbBusy=false; } });
$('buzzerTest').addEventListener('click',async()=>{ if(buzzerBusy) return; buzzerBusy=true; try{ await sendCommand('/api/buzzer/test',{}); }finally{ buzzerBusy=false; } });
$('buzzerStop').addEventListener('click',async()=>{ if(buzzerBusy) return; buzzerBusy=true; try{ await sendCommand('/api/buzzer/stop',{}); }finally{ buzzerBusy=false; } });
$('ledTestBlue').addEventListener('click',async()=>{ if(ledBlueBusy) return; ledBlueBusy=true; try{ await sendCommand('/api/led/test',{led:'blue',on:!(current&&current.indBlueTest===true)}); }finally{ ledBlueBusy=false; } });
$('ledTestRed').addEventListener('click',async()=>{ if(ledRedBusy) return; ledRedBusy=true; try{ await sendCommand('/api/led/test',{led:'red',on:!(current&&current.indRedTest===true)}); }finally{ ledRedBusy=false; } });

// ---- Admin panel: mirror + buzzer settings -----------------------------
const adminOverlay=$('adminOverlay'), adminBtn=$('adminBtn'), adminBody=$('adminBody'), adminHint=$('adminHint');
let adm=null, admBusy=false;

function admHintMsg(msg,cls){ adminHint.textContent=msg; adminHint.className='adm-hint'+(cls?' '+cls:''); }
function mkEl(tag,cls,txt){ const e=document.createElement(tag); if(cls)e.className=cls; if(txt!=null)e.textContent=txt; return e; }

async function loadAdmin(){
 try{
  const r=await fetch('/api/admin/settings',{cache:'no-store'});
  if(!r.ok) throw new Error('HTTP '+r.status);
  const j=await r.json();
  adm=(j&&j.settings)?j.settings:null;
  if(adm) buildAdmin(); else admHintMsg('No settings returned','err');
 }catch(e){ admHintMsg('Could not load settings','err'); }
}

async function postSettings(patch){
 if(admBusy) return; admBusy=true; admHintMsg('Saving…');
 try{
  const r=await fetch('/api/admin/settings',{method:'POST',cache:'no-store',headers:{'Content-Type':'application/json'},body:JSON.stringify(patch)});
  if(!r.ok) throw new Error('HTTP '+r.status);
  const j=await r.json();
  if(j&&j.settings) adm=j.settings;
  buildAdmin(); admHintMsg('Saved ✓','ok');
  setTimeout(()=>admHintMsg('Changes apply live.'),1500);
 }catch(e){ admHintMsg('Save failed','err'); }
 finally{ admBusy=false; }
}

function stepperRow(label,o){
 const row=mkEl('div','adm-row'); row.appendChild(mkEl('label',null,label));
 const wrap=mkEl('div','stepper');
 const minus=mkEl('button',null,'−'), val=mkEl('span','val'), plus=mkEl('button',null,'+');
 const scale=o.scale||1;
 val.textContent=String(Math.round(Number(adm[o.f])/scale));
 minus.addEventListener('click',()=>stepVal(o,-1));
 plus.addEventListener('click',()=>stepVal(o,1));
 wrap.appendChild(minus); wrap.appendChild(val); wrap.appendChild(plus);
 row.appendChild(wrap); return row;
}
function stepVal(o,dir){
 const scale=o.scale||1, step=o.step||1;
 let v=Number(adm[o.f])/scale + dir*step;
 const lo=o.min/scale, hi=o.max/scale;
 if(v<lo)v=lo; if(v>hi)v=hi;
 postSettings({[o.f]:v*scale});
}
function toggleRow(label,field){
 const row=mkEl('div','adm-row'); row.appendChild(mkEl('label',null,label));
 const b=mkEl('button','adm-toggle'+(adm[field]?' on':'')); b.setAttribute('aria-pressed',adm[field]?'true':'false');
 b.addEventListener('click',()=>postSettings({[field]:!adm[field]}));
 row.appendChild(b); return row;
}

function buildAdmin(){
 if(!adm) return;
 adminBody.innerHTML='';

 // --- Auto motor control ---
 const am=mkEl('section','adm-sec');
 am.appendChild(mkEl('h3',null,'Auto motor control'));
 am.appendChild(mkEl('p','adm-note','When water drops to Auto ON level, ESP32 presses START. If the pump has no power it retries every few minutes until the water litres start rising. It presses STOP (3 times) only at Auto OFF level when ESP32 itself started this cycle — never for a manual start.'));
 am.appendChild(toggleRow('Auto ON enabled','autoOnEnabled'));
 am.appendChild(stepperRow('Auto ON at (%)',{f:'autoOnPercent',min:5,max:95,step:1}));
 am.appendChild(stepperRow('ON retry (min)',{f:'autoOnRetryMs',min:30000,max:900000,step:1,scale:60000}));
 am.appendChild(toggleRow('Auto OFF enabled','autoOffEnabled'));
 am.appendChild(stepperRow('Auto OFF at (%)',{f:'autoOffPercent',min:10,max:100,step:1}));
 adminBody.appendChild(am);

 // --- Buzzer ---
 const buz=mkEl('section','adm-sec');
 buz.appendChild(mkEl('h3',null,'Buzzer'));
 buz.appendChild(mkEl('p','adm-note','Beeps when the tank reaches the alert level. Press the button once to stop it; it re-arms when the level drops below the re-arm level. Changes save automatically.'));
 buz.appendChild(toggleRow('Enabled','buzzerEnabled'));
 buz.appendChild(stepperRow('Alert level (%)',{f:'buzzerFullPercent',min:50,max:100,step:1}));
 buz.appendChild(stepperRow('Re-arm level (%)',{f:'buzzerRearmPercent',min:0,max:99,step:1}));
 buz.appendChild(stepperRow('Ring time (s)',{f:'buzzerDurationMs',min:1000,max:600000,step:5,scale:1000}));
 adminBody.appendChild(buz);

 // --- Mirror light ---
 const mir=mkEl('section','adm-sec');
 mir.appendChild(mkEl('h3',null,'Mirror light'));
 mir.appendChild(mkEl('p','adm-note','Ultrasonic sensor is off for now (a future sensor will be used). Use the dashboard button or press the physical button once to turn the mirror light ON/OFF. While the buzzer is beeping, the button stops the buzzer first.'));
 mir.appendChild(toggleRow('Ultrasonic sensor (future)','mirrorEnabled'));
 adminBody.appendChild(mir);
}

function openAdmin(){ adminOverlay.classList.add('open'); adminOverlay.setAttribute('aria-hidden','false'); adminBtn.setAttribute('aria-pressed','true'); loadAdmin(); }
function closeAdmin(){ adminOverlay.classList.remove('open'); adminOverlay.setAttribute('aria-hidden','true'); adminBtn.setAttribute('aria-pressed','false'); }
adminBtn.addEventListener('click',()=>{ adminOverlay.classList.contains('open')?closeAdmin():openAdmin(); });
$('adminClose').addEventListener('click',closeAdmin);
adminOverlay.addEventListener('click',e=>{ if(e.target===adminOverlay) closeAdmin(); });
$('adminReload').addEventListener('click',loadAdmin);
document.addEventListener('keydown',e=>{ if(e.key==='Escape'&&adminOverlay.classList.contains('open')) closeAdmin(); });

render(current);
pollState();
})();
</script>
</body>
</html>)WTDASH";

/* ==========================================================================
   HC-SR04 LIVE DIAGNOSTIC PAGE  (http://192.168.4.1/hc)
   A small self-contained page that polls /api/hc and shows the raw sensor
   pipeline so the mirror detection can be watched and tuned without a USB
   serial connection.
   ========================================================================== */
static const char HC_HTML[] PROGMEM = R"WTHC(<!doctype html>
<html lang="en"><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>ESP32_B · HC-SR04</title>
<style>
:root{color-scheme:dark}
*{box-sizing:border-box}
body{margin:0;font:15px/1.4 system-ui,-apple-system,Segoe UI,Roboto,sans-serif;background:#0f141b;color:#e7edf5;padding:14px}
h1{font-size:17px;margin:0 0 4px}
.sub{color:#8ea0b5;font-size:12px;margin-bottom:12px}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(130px,1fr));gap:8px;margin-bottom:12px}
.card{background:#182130;border:1px solid #24314a;border-radius:10px;padding:9px 11px}
.card .k{color:#8ea0b5;font-size:11px;text-transform:uppercase;letter-spacing:.04em}
.card .v{font-size:22px;font-weight:600;margin-top:2px}
.big{font-size:30px}
.on{color:#4ade80}.off{color:#64748b}.warn{color:#fbbf24}.bad{color:#f87171}
.row{display:flex;flex-wrap:wrap;gap:6px;margin-bottom:12px}
.chip{border:1px solid #24314a;border-radius:999px;padding:4px 10px;font-size:12px;color:#8ea0b5}
.chip.a{border-color:#4ade80;color:#4ade80}
.chip.n{border-color:#38bdf8;color:#38bdf8}
.chip.p{border-color:#f87171;color:#f87171;background:#3a1620}
.chip.r{border-color:#fbbf24;color:#fbbf24}
table{width:100%;border-collapse:collapse;font-size:12px;font-variant-numeric:tabular-nums}
th,td{padding:3px 6px;text-align:right;border-bottom:1px solid #1e2a3d}
th{color:#8ea0b5;font-weight:500;position:sticky;top:0;background:#0f141b}
td:first-child,th:first-child{text-align:left}
.wrap{max-height:46vh;overflow:auto;border:1px solid #24314a;border-radius:10px}
.note{color:#8ea0b5;font-size:12px;margin-top:10px}
.err{color:#f87171}
</style></head><body>
<h1>HC-SR04 live diagnostics</h1>
<div class="sub">ESP32_B · updates ~4×/sec · <span id="conn" class="off">connecting…</span></div>

<div class="grid">
 <div class="card"><div class="k">Distance</div><div class="v big" id="dist">–</div></div>
 <div class="card"><div class="k">Raw</div><div class="v" id="raw">–</div></div>
 <div class="card"><div class="k">Reversals</div><div class="v" id="rev">–</div></div>
 <div class="card"><div class="k">Spread</div><div class="v" id="spread">–</div></div>
 <div class="card"><div class="k">Background</div><div class="v" id="base">–</div></div>
 <div class="card"><div class="k">Echo</div><div class="v" id="echo">–</div></div>
</div>

<div class="row" id="chips"></div>

<div class="wrap"><table>
 <thead><tr><th>time</th><th>raw</th><th>dist</th><th>base</th><th>valid</th><th>stbl</th><th>appr</th><th>near</th><th>steps</th><th>run</th><th>person</th><th>relay1</th></tr></thead>
 <tbody id="log"></tbody>
</table></div>

<div class="note">Watch this while standing still (should stay CLEAR) and while walking toward the sensor.
Tell me: what is <b>dist</b> vs <b>base</b> with nobody there, and how <b>rev</b>/<b>stable</b>/<b>person</b> change as you walk up.
The mirror lights <b>immediately</b> when a smooth reading (≤ <span id="maxRev">?</span> direction reversals of ≥ <span id="revCm">?</span> cm)
is within <span id="onCm">?</span> cm and at least <span id="drop">?</span> cm closer than the background, then turns off <b>1 s</b> after the person leaves.</div>

<script>
(function(){
'use strict';
var $=function(id){return document.getElementById(id);};
function f(v,d){return (typeof v==='number'&&isFinite(v))?v.toFixed(d===undefined?1:d):'–';}
function fmt(ms){var s=ms/1000;return s.toFixed(1)+'s';}
function render(s){
 $('conn').textContent='live'; $('conn').className='on';
 $('dist').textContent=f(s.dist,1)+' cm';
 $('dist').className='v big '+(s.person?'on':(s.near?'warn':'off'));
 $('raw').textContent=f(s.raw,1)+' cm';
 $('rev').textContent=s.rev+' / '+s.maxRev;
 $('rev').className='v '+(s.rev<=s.maxRev?'on':'bad');
 $('spread').textContent=f(s.spread,1)+' cm';
 $('base').textContent=f(s.base,1)+' cm';
 $('echo').textContent=(s.echoUs||0)+' µs';
 $('drop').textContent=s.dropCm; $('onCm').textContent=s.onCm;
 $('maxRev').textContent=s.maxRev; $('revCm').textContent=s.revCm;
 var c=[];
 c.push('<span class="chip '+(s.valid?'a':'')+'">valid '+(s.valid?'1':'0')+'</span>');
 c.push('<span class="chip '+(s.stable?'a':'')+'">stable '+(s.stable?'1':'0')+'</span>');
 c.push('<span class="chip '+(s.appr?'a':'')+'">approach '+(s.appr?'1':'0')+'</span>');
 c.push('<span class="chip '+(s.near?'n':'')+'">near '+(s.near?'1':'0')+'</span>');
 c.push('<span class="chip '+(s.warm?'r':'')+'">warm-up '+(s.warm?'1':'0')+'</span>');
 c.push('<span class="chip">steps '+s.steps+'</span>');
 c.push('<span class="chip">run '+s.run+'</span>');
 c.push('<span class="chip '+(s.person?'p':'')+'">person '+(s.person?'YES':'no')+'</span>');
 c.push('<span class="chip '+(s.relay1?'r':'')+'">relay1 '+(s.relay1?'ON':'off')+'</span>');
 $('chips').innerHTML=c.join('');
 var rows='';
 var log=s.log||[];
 for(var i=log.length-1;i>=0;i--){
  var e=log[i];
  var F=e.f;
  rows+='<tr><td>'+fmt(e.t)+'</td><td>'+f(e.raw,0)+'</td><td>'+f(e.d,0)+'</td><td>'+f(e.b,0)+'</td>'+
        '<td>'+((F&1)?'1':'0')+'</td><td>'+((F&32)?'1':'0')+'</td><td>'+((F&2)?'1':'0')+'</td><td>'+((F&4)?'1':'0')+'</td>'+
        '<td>'+e.s+'</td><td>'+e.r+'</td><td>'+((F&8)?'<b class="bad">Y</b>':'0')+'</td><td>'+((F&16)?'ON':'0')+'</td></tr>';
 }
 $('log').innerHTML=rows;
}
function fail(){ $('conn').textContent='ESP32_B unreachable'; $('conn').className='err'; }
function poll(){
 fetch('/api/hc',{cache:'no-store'}).then(function(r){if(!r.ok)throw 0;return r.json();})
  .then(render).catch(fail);
}
poll(); setInterval(poll,250);
})();
</script>
</body></html>)WTHC";

/* ==========================================================================
   GLOBAL STATE
   ========================================================================== */

WebServer server(80);
U8G2_SSD1306_128X64_NONAME_F_HW_I2C display(U8G2_R0, U8X8_PIN_NONE, PIN_I2C_SCL, PIN_I2C_SDA);
bool oledReady = false;

// --- Persistent configuration / admin ---
Preferences prefsB;
AppSettings settings;
bool     settingsDirty = false;
uint32_t lastSettingsPushMs = 0;
uint32_t aDesiredRevision = 0;
uint32_t aSeenRevision = 0;
bool     haveASettingsRevision = false;
volatile bool rebootARequested = false;

// --- History / event storage ---
uint32_t historySeq = 0;
uint32_t historyLineCount = 0;
uint32_t historyLastSampleMs = 0;
uint32_t eventSeq = 0;
uint32_t lastEventLogMs[16] = {0};

// --- ESP32_A diagnostics ---
uint8_t  lastAValidEchoes = 0;
uint8_t  lastATimeoutEchoes = 0;
uint8_t  lastAResetReason = 0;
uint32_t lastAQueueDrops = 0;

// --- ESP32_A water data ---
bool     haveValidWater = false;
bool     lastPacketValid = false;
float    lastValidPercent = 0.0f;
float    lastValidDistanceCm = 0.0f;
uint16_t lastValidLitres = 0;
// --- Filling detection (blue LED) ---
// fillingActive is true while the tank litres are rising (real filling).
// Computed on ESP32_B from the reported litres (immediate, no % window).
bool     fillingActive = false;
uint16_t fillLastLitres = 0;
bool     fillHaveRef = false;
uint32_t fillLastEvalMs = 0;
uint8_t  fillUpCount = 0;          // consecutive rising litre samples
uint32_t fillLastRiseMs = 0;       // last time litres increased
uint32_t lastValidRxMs = 0;
uint32_t lastAnyRxMs = 0;
uint32_t lastSeq = 0;
uint32_t lastAUptimeMs = 0;
bool     haveSeq = false;
uint16_t lastFlags = 0;
uint8_t  aProtocolVersion = PROTOCOL_VERSION;

// --- Buzzer ---
bool     buzzerAlerting = false;      // level-based full-tank alert
bool     buzzerTesting = false;
bool     buzzerArmed = true;
bool     buzzerOutputOn = false;      // current beep phase (RED LED follows this)
uint32_t buzzerStartMs = 0;
uint32_t buzzerTestStartMs = 0;
uint8_t  fullConfirmCount = 0;
bool     warnBeepActive = false;     // one short confirmation beep on a red-warning rate change
uint32_t warnBeepStartMs = 0;
uint32_t warnBeepLastMs = 0;

// --- HC-SR04 / Relay 1 ---
volatile uint32_t hcRiseUs = 0;
volatile uint32_t hcFallUs = 0;
volatile bool     hcEchoActive = false;
volatile bool     hcEchoComplete = false;
bool     hcWaiting = false;
uint32_t hcWaitDeadlineUs = 0;
uint32_t hcNextSampleMs = 0;

float    hcRing[HC_FILTER_SAMPLES];
bool     hcRingValid[HC_FILTER_SAMPLES];
uint8_t  hcRingHead = 0;
uint8_t  hcRingValidCount = 0;  // valid echoes currently in the window
float    hcDistanceCm = 0.0f;
float    hcBaselineCm = 0.0f;   // learned empty-room background distance (0 = not yet learned)
float    hcSpreadCm = 0.0f;     // spread of the current window (diagnostics)
uint8_t  hcReversals = 0;       // direction reversals in the current window (diagnostics)
bool     hcStableNow = false;   // window is smooth enough to trust (stability gate)
bool     hcPrevTrusted = false; // previous window was trusted (approach-step chaining)
uint8_t  hcNearRun = 0;         // consecutive accepted near readings
uint8_t  hcClosingSteps = 0;    // consecutive approach steps seen (readings getting closer)
float    hcLastMedianCm = 0.0f; // previous accepted distance (stability + approach detection)
uint8_t  hcStableCount = 0;     // consecutive stable readings (background re-learn gate)
uint32_t hcWarmupStartMs = 0;   // detection is paused for HC_WARMUP_MS after this
uint32_t hcLastEchoUs = 0;      // last raw echo width (diagnostics)
float    hcLastRawCm = 0.0f;    // last raw distance before filtering (diagnostics)
bool     hcHaveRaw = false;     // a raw echo has been captured (diagnostics)
bool     hcNewSample = false;   // a fresh sample is ready to log (diagnostics)
uint16_t hcDebugCount = 0;      // diagnostic line divider

// --- HC-SR04 live diagnostic log (served by the /hc web page) ---
static const uint8_t HC_LOG_N = 48;   // last N samples kept for the web page
struct HcLogEntry {
  uint32_t ms;
  float    rawCm;
  float    distCm;
  float    baseCm;
  uint8_t  flags;    // bit0 valid, bit1 approach, bit2 near, bit3 person, bit4 relay1, bit5 stable
  uint8_t  steps;
  uint8_t  run;
};
HcLogEntry hcLog[HC_LOG_N];
uint8_t  hcLogHead = 0;   // next write index
uint8_t  hcLogCount = 0;  // number of stored entries (<= HC_LOG_N)
// Live mirror-detection state exposed to the dashboard/API for debugging.
bool     mirrorApproachNow = false;
bool     mirrorNearNow = false;
bool     mirrorWarmupNow = false;
bool     hcValid = false;
bool     haveHcReading = false;
uint32_t lastValidHcMs = 0;
uint32_t hcNearSinceMs = 0;
uint32_t hcFarSinceMs = 0;
uint32_t personClearSinceMs = 0;   // start of the 1 s mirror off-delay
uint32_t autoRelay1OnSinceMs = 0;
bool     autoRelay1On = false;
bool     personDetected = false;
bool     autoBlocked = false;

bool     mirrorOverride = false;
bool     relay1On = false;
bool     relay2On = false;

// --- Two-way ESP-NOW status to ESP32_A ---
uint32_t statusSeq = 0;
uint32_t lastAckSeq = 0;
uint32_t lastStatusTxMs = 0;

// --- Motor RF momentary outputs ---
bool     motorStartPressed = false;
bool     motorStopPressed = false;
uint32_t motorStartMs = 0;
uint32_t motorStopMs = 0;

// --- Automatic motor control ---
bool     autoMotorCycleArmed = false;   // ESP32 started this cycle -> may auto-off
bool     autoMotorFillingWait = false;  // ON was pressed; waiting for litres to rise
uint32_t autoMotorLastOnMs = 0;
uint16_t autoMotorOnRefLitres = 0;
uint8_t  autoOffPulsesLeft = 0;
uint32_t autoOffNextPulseMs = 0;
bool     autoOffPulseHigh = false;
uint32_t autoOffPulseReleaseMs = 0;
static const uint32_t AUTO_OFF_PULSE_HOLD_MS = 150;
static const uint32_t AUTO_OFF_PULSE_GAP_MS  = 150;   // 150ms on + 150ms gap = 300ms period
static const uint8_t  AUTO_OFF_PULSE_COUNT   = 3;

// --- ESP-NOW receive queue ---
struct RxItem {
  uint8_t data[64];
  uint8_t len;
  uint8_t src[6];
};
QueueHandle_t rxQueue = nullptr;

// --- Physical button ---
int      buttonLastReading = HIGH;
bool     buttonStableState = HIGH;
uint32_t buttonLastChangeMs = 0;
bool     buttonPressActive = false;
uint32_t buttonPressStartMs = 0;

// --- OLED/status ---
uint32_t lastOledMs = 0;
bool     prevOnline = false;
bool     prevLinkOnline = false;
bool     prevBlue = false;
bool     prevRed = false;

// --- Indicator LED test overrides (dashboard test buttons) ---
// While a flag is true the matching indicator LED is forced ON. Toggle from the
// dashboard.
bool     indBlueTestOn = false;
bool     indRedTestOn  = false;

// --- Low-water RED LED warning ---
uint8_t  redWarnBand = 0;          // 0 = none, else the active threshold (5/10/15/20/25)
uint32_t redWarnBandStartMs = 0;   // phase origin for the current band's blink

/* ==========================================================================
   CRC16-CCITT (identical to ESP32_A)
   ========================================================================== */

uint16_t crc16(const uint8_t *data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (uint8_t b = 0; b < 8; b++) {
      if (crc & 0x8000) crc = (uint16_t)((crc << 1) ^ 0x1021);
      else              crc = (uint16_t)(crc << 1);
    }
  }
  return crc;
}

void sendApiError(int code, const char *message);
bool computeLinkOnline();
bool computeOnline();

/* ==========================================================================
   PERSISTENT SETTINGS
   ========================================================================== */

void defaultSettings(AppSettings &c) {
  memset(&c, 0, sizeof(c));
  c.magic = B_SETTINGS_MAGIC;
  c.version = B_SETTINGS_VERSION;
  c.revision = 1;
  c.aRevision = 1;
  c.fullDistanceCm = 18.0f;
  c.emptyDistanceCm = 85.0f;
  c.emptyDeadbandCm = 0.0f;
  c.tankCapacityL = 750.0f;
  c.sensorMinCm = 2.0f;
  c.sensorMaxCm = 200.0f;
  c.smoothAlpha = 0.50f;
  c.jumpLimitCm = 15.0f;
  c.stuckTimeoutMs = 86400000UL;
  c.measurePeriodMs = 500;
  c.sampleSpacingMs = 60;
  c.jumpConfirm = 2;
  c.samplesPerCycle = 5;

  c.mirrorEnabled = 0;   // HC-SR04 mirror sensor OFF by default (enable in Admin)
  c.mirrorOnCm = 100.0f;
  c.mirrorOffCm = 105.0f;
  c.mirrorOnConfirmMs = (uint16_t)HC_MIN_ON_CONFIRM_MS;
  c.mirrorOffConfirmMs = 0;
  c.mirrorInvalidHoldoffMs = 0;
  c.mirrorMaxOnMinutes = 0;

  c.buzzerEnabled = 1;
  c.buzzerIntensity = 100;
  c.buzzerConfirmReadings = FULL_CONFIRM_READINGS;
  c.buzzerFullPercent = FULL_LEVEL_PERCENT;
  c.buzzerRearmPercent = REARM_PERCENT;
  c.buzzerDurationMs = BUZZER_ALERT_MAX_MS;
  c.buzzerBeepPeriodMs = BUZZER_BEEP_PERIOD_MS;
  c.buzzerBeepOnMs = BUZZER_BEEP_ON_MS;

  c.oledShow = OLED_SHOW_PERCENT | OLED_SHOW_LINK | OLED_SHOW_BOTTOM_L;
  c.oledPercentSize = 5;
  c.oledLitresSize = 2;
  c.oledBottomSize = 1;
  c.oledContrast = 255;
  c.oledInvert = 0;

  c.historyIntervalSec = 300;
  c.historyRetentionDays = 4;
  c.historyEnabled = 1;

  c.autoOnEnabled = 1;
  c.autoOffEnabled = 1;
  c.reserved6[0] = 0;
  c.reserved6[1] = 0;
  c.autoOnPercent = 25.0f;
  c.autoOffPercent = 80.0f;
  c.autoOnRetryMs = 300000UL;   // 5 minutes
}

void clampSettings(AppSettings &c) {
  if (!isfinite(c.fullDistanceCm)) c.fullDistanceCm = 18.0f;
  if (!isfinite(c.emptyDistanceCm)) c.emptyDistanceCm = 85.0f;
  if (!isfinite(c.emptyDeadbandCm)) c.emptyDeadbandCm = 0.0f;
  if (!isfinite(c.tankCapacityL)) c.tankCapacityL = 750.0f;
  if (!isfinite(c.sensorMinCm)) c.sensorMinCm = 2.0f;
  if (!isfinite(c.sensorMaxCm)) c.sensorMaxCm = 200.0f;
  if (!isfinite(c.smoothAlpha)) c.smoothAlpha = 0.50f;
  if (!isfinite(c.jumpLimitCm)) c.jumpLimitCm = 15.0f;
  if (!isfinite(c.mirrorOnCm)) c.mirrorOnCm = 100.0f;
  if (!isfinite(c.mirrorOffCm)) c.mirrorOffCm = 105.0f;
  if (!isfinite(c.buzzerFullPercent)) c.buzzerFullPercent = 95.0f;
  if (!isfinite(c.buzzerRearmPercent)) c.buzzerRearmPercent = 92.0f;

  c.fullDistanceCm = constrain(c.fullDistanceCm, 1.0f, 200.0f);
  c.emptyDistanceCm = constrain(c.emptyDistanceCm, 1.0f, 400.0f);

  // "Full" must be closer to the downward-facing sensor than "empty".
  // Reversing these silently inverts every percentage, so never allow it.
  if (c.emptyDistanceCm < c.fullDistanceCm) {
    float t = c.fullDistanceCm;
    c.fullDistanceCm = c.emptyDistanceCm;
    c.emptyDistanceCm = t;
  }
  if (c.emptyDistanceCm - c.fullDistanceCm < 5.0f) {
    c.fullDistanceCm = 18.0f;
    c.emptyDistanceCm = 85.0f;
  }
  c.emptyDeadbandCm = constrain(c.emptyDeadbandCm, 0.0f, 20.0f);
  c.sensorMinCm = constrain(c.sensorMinCm, 1.0f, 100.0f);
  c.sensorMaxCm = constrain(c.sensorMaxCm, c.sensorMinCm + 5.0f, 400.0f);
  if (c.sensorMaxCm < c.emptyDistanceCm + 5.0f) {
    c.sensorMaxCm = constrain(c.emptyDistanceCm + 50.0f, c.sensorMinCm + 5.0f, 400.0f);
  }
  c.tankCapacityL = constrain(c.tankCapacityL, 1.0f, 65000.0f);
  c.smoothAlpha = constrain(c.smoothAlpha, 0.05f, 1.00f);
  c.jumpLimitCm = constrain(c.jumpLimitCm, 5.0f, 200.0f);
  c.jumpConfirm = constrain(c.jumpConfirm, 1, 10);
  c.samplesPerCycle = constrain(c.samplesPerCycle, 3, 9);
  c.measurePeriodMs = constrain(c.measurePeriodMs, 200, 10000);
  c.sampleSpacingMs = constrain(c.sampleSpacingMs, 20, 500);
  c.stuckTimeoutMs = constrain(c.stuckTimeoutMs, 10000UL, 86400000UL);

  c.mirrorEnabled = c.mirrorEnabled ? 1 : 0;
  c.mirrorOnCm = constrain(c.mirrorOnCm, 5.0f, 300.0f);
  c.mirrorOffCm = constrain(c.mirrorOffCm, c.mirrorOnCm + 1.0f, 400.0f);
  c.mirrorOnConfirmMs = constrain(c.mirrorOnConfirmMs, (uint16_t)HC_MIN_ON_CONFIRM_MS, (uint16_t)10000);
  c.mirrorOffConfirmMs = 0;
  c.mirrorInvalidHoldoffMs = 0;
  c.mirrorMaxOnMinutes = constrain(c.mirrorMaxOnMinutes, 0, 1440);

  c.buzzerEnabled = c.buzzerEnabled ? 1 : 0;
  c.buzzerIntensity = constrain(c.buzzerIntensity, 0, 100);
  c.buzzerConfirmReadings = constrain(c.buzzerConfirmReadings, 1, 20);
  c.buzzerFullPercent = constrain(c.buzzerFullPercent, 50.0f, 100.0f);
  c.buzzerRearmPercent = constrain(c.buzzerRearmPercent, 0.0f, c.buzzerFullPercent - 1.0f);
  c.buzzerDurationMs = constrain(c.buzzerDurationMs, 1000UL, 600000UL);
  c.buzzerBeepPeriodMs = constrain(c.buzzerBeepPeriodMs, 100, 5000);
  c.buzzerBeepOnMs = constrain(c.buzzerBeepOnMs, 10, c.buzzerBeepPeriodMs);

  c.oledShow = (c.oledShow & 0x3F) & ~OLED_SHOW_LITRES;
  c.oledPercentSize = constrain(c.oledPercentSize, 1, 6);
  c.oledLitresSize = constrain(c.oledLitresSize, 1, 6);
  c.oledBottomSize = constrain(c.oledBottomSize, 1, 4);
  c.oledContrast = constrain(c.oledContrast, 1, 255);
  c.oledInvert = c.oledInvert ? 1 : 0;

  c.historyIntervalSec = constrain(c.historyIntervalSec, HISTORY_MIN_INTERVAL_SEC, HISTORY_MAX_INTERVAL_SEC);
  c.historyRetentionDays = constrain(c.historyRetentionDays, 1, 30);
  c.historyEnabled = c.historyEnabled ? 1 : 0;

  c.autoOnEnabled = c.autoOnEnabled ? 1 : 0;
  c.autoOffEnabled = c.autoOffEnabled ? 1 : 0;
  c.autoOnPercent = constrain(c.autoOnPercent, 5.0f, 95.0f);
  c.autoOffPercent = constrain(c.autoOffPercent, c.autoOnPercent + 1.0f, 100.0f);
  c.autoOnRetryMs = constrain(c.autoOnRetryMs, 30000UL, 900000UL);   // 30 s .. 15 min

  if (c.aRevision == 0) c.aRevision = 1;
  if (c.revision == 0) c.revision = 1;
}

bool loadSettings() {
  prefsB.begin("water-b", false);
  size_t got = prefsB.getBytesLength("cfg");
  bool valid = false;
  bool migrated = false;
  if (got == sizeof(settings)) {
    prefsB.getBytes("cfg", &settings, sizeof(settings));
    valid = settings.magic == B_SETTINGS_MAGIC && settings.version == B_SETTINGS_VERSION;
  }
  if (!valid) {
    defaultSettings(settings);
    migrated = true;
  } else if (fabsf(settings.fullDistanceCm - 29.0f) < 0.2f &&
             fabsf(settings.emptyDistanceCm - 76.0f) < 0.2f) {
    // Migrate old calibration to corrected tank model (18 cm full / 85 cm empty).
    settings.fullDistanceCm = 18.0f;
    settings.emptyDistanceCm = 85.0f;
    settings.emptyDeadbandCm = 0.0f;
    settings.sensorMaxCm = 200.0f;
    settings.smoothAlpha = 0.50f;
    settings.jumpLimitCm = 15.0f;
    settings.jumpConfirm = 2;
    settings.measurePeriodMs = 500;
    settings.stuckTimeoutMs = 86400000UL;
    settings.aRevision = settings.aRevision + 1;
    migrated = true;
  }
  if (migrated) prefsB.putBytes("cfg", &settings, sizeof(settings));
  clampSettings(settings);
  aDesiredRevision = settings.aRevision;
  return true;
}

void saveSettings() {
  prefsB.putBytes("cfg", &settings, sizeof(settings));
  settingsDirty = false;
  aDesiredRevision = settings.aRevision;
  DBG("[CFG] saved rev=%lu aRev=%lu\n",
      (unsigned long)settings.revision, (unsigned long)settings.aRevision);
}

bool aFieldsEqual(const AppSettings &a, const AppSettings &b) {
  return a.fullDistanceCm == b.fullDistanceCm &&
         a.emptyDistanceCm == b.emptyDistanceCm &&
         a.emptyDeadbandCm == b.emptyDeadbandCm &&
         a.tankCapacityL == b.tankCapacityL &&
         a.sensorMinCm == b.sensorMinCm &&
         a.sensorMaxCm == b.sensorMaxCm &&
         a.smoothAlpha == b.smoothAlpha &&
         a.jumpLimitCm == b.jumpLimitCm &&
         a.stuckTimeoutMs == b.stuckTimeoutMs &&
         a.measurePeriodMs == b.measurePeriodMs &&
         a.sampleSpacingMs == b.sampleSpacingMs &&
         a.jumpConfirm == b.jumpConfirm &&
         a.samplesPerCycle == b.samplesPerCycle;
}

void commitSettings(const AppSettings &old) {
  bool any = memcmp(&old, &settings, sizeof(settings)) != 0;
  if (!any) return;
  settings.revision = old.revision + 1;
  if (!aFieldsEqual(old, settings)) {
    settings.aRevision = old.aRevision + 1;
    aDesiredRevision = settings.aRevision;
    lastSettingsPushMs = 0;
  }
  saveSettings();
}

SettingsPacket makeSettingsPacket() {
  SettingsPacket p;
  memset(&p, 0, sizeof(p));
  p.magic = PKT_MAGIC;
  p.version = PROTOCOL_VERSION;
  p.type = PKT_SETTINGS;
  p.revision = settings.aRevision;
  p.fullDistanceCm = settings.fullDistanceCm;
  p.emptyDistanceCm = settings.emptyDistanceCm;
  p.emptyDeadbandCm = settings.emptyDeadbandCm;
  p.tankCapacityL = settings.tankCapacityL;
  p.sensorMinCm = settings.sensorMinCm;
  p.sensorMaxCm = settings.sensorMaxCm;
  p.smoothAlpha = settings.smoothAlpha;
  p.jumpLimitCm = settings.jumpLimitCm;
  p.stuckTimeoutMs = settings.stuckTimeoutMs;
  p.measurePeriodMs = settings.measurePeriodMs;
  p.sampleSpacingMs = settings.sampleSpacingMs;
  p.jumpConfirm = settings.jumpConfirm;
  p.samplesPerCycle = settings.samplesPerCycle;
  p.crc = crc16((const uint8_t *)&p, offsetof(SettingsPacket, crc));
  return p;
}

bool pushSettingsToA() {
  SettingsPacket p = makeSettingsPacket();
  esp_err_t err = esp_now_send(ESP32_A_MAC, (const uint8_t *)&p, sizeof(p));
  lastSettingsPushMs = millis();
  if (err != ESP_OK) DBG("[CFG] settings push failed: %d\n", (int)err);
  return err == ESP_OK;
}

void serviceSettingsSync() {
  if (aProtocolVersion < 2) return;
  if (haveASettingsRevision && aSeenRevision == aDesiredRevision) return;
  uint32_t waitMs = computeLinkOnline() ? 2000UL : 8000UL;
  if ((uint32_t)(millis() - lastSettingsPushMs) < waitMs) return;
  pushSettingsToA();
}

void sendCommandToA(uint8_t command, bool pressed) {
  CommandPacket cmd;
  memset(&cmd, 0, sizeof(cmd));
  cmd.magic = PKT_MAGIC;
  cmd.version = aProtocolVersion;
  cmd.type = PKT_COMMAND;
  cmd.command = command;
  cmd.pressed = pressed ? 1 : 0;
  cmd.seq = ++statusSeq;
  cmd.uptimeMs = millis();
  cmd.crc = crc16((const uint8_t *)&cmd, offsetof(CommandPacket, crc));
  esp_now_send(ESP32_A_MAC, (const uint8_t *)&cmd, sizeof(cmd));
}

/* ==========================================================================
   HISTORY / EVENT LOG (LittleFS)
   ========================================================================== */

bool appendCsvLine(const char *path, const String &line) {
  File f = LittleFS.open(path, FILE_APPEND);
  if (!f) return false;
  size_t written = f.print(line);
  f.print('\n');
  f.close();
  return written > 0;
}

uint32_t countCsvLines(const char *path) {
  File f = LittleFS.open(path, "r");
  if (!f) return 0;
  uint32_t n = 0;
  while (f.available()) {
    String line = f.readStringUntil('\n');
    line.trim();
    if (line.length()) n++;
  }
  f.close();
  return n;
}

void compactCsv(const char *path, uint32_t keepLines) {
  File src = LittleFS.open(path, "r");
  if (!src) return;
  uint32_t total = 0;
  while (src.available()) {
    String line = src.readStringUntil('\n');
    line.trim();
    if (line.length()) total++;
  }
  if (total <= keepLines + 20) { src.close(); return; }

  src.seek(0);
  File tmp = LittleFS.open("/tmpcsv.tmp", "w");
  if (!tmp) { src.close(); return; }
  uint32_t skip = total - keepLines;
  uint32_t idx = 0;
  while (src.available()) {
    String line = src.readStringUntil('\n');
    line.trim();
    if (!line.length()) continue;
    if (idx++ < skip) continue;
    tmp.print(line);
    tmp.print('\n');
  }
  tmp.close();
  src.close();
  LittleFS.remove(path);
  LittleFS.rename("/tmpcsv.tmp", path);
  DBG("[HIST] compacted %s to %lu lines\n", path, (unsigned long)keepLines);
}

void loadHistoryMeta() {
  File f = LittleFS.open(HISTORY_FILE, "r");
  historySeq = 0;
  historyLineCount = 0;
  if (f) {
    while (f.available()) {
      String line = f.readStringUntil('\n');
      line.trim();
      if (!line.length()) continue;
      historyLineCount++;
      int comma = line.indexOf(',');
      if (comma > 0) historySeq = strtoul(line.substring(0, comma).c_str(), nullptr, 10);
    }
    f.close();
  }
  eventSeq = 0;
  File e = LittleFS.open(EVENTS_FILE, "r");
  if (e) {
    while (e.available()) {
      String line = e.readStringUntil('\n');
      line.trim();
      if (!line.length()) continue;
      eventSeq++;
    }
    e.close();
  }
  DBG("[HIST] %lu samples, seq=%lu, events=%lu\n",
      (unsigned long)historyLineCount, (unsigned long)historySeq,
      (unsigned long)eventSeq);
}

void appendHistorySample(bool valid, float percent, uint16_t litres, float distanceCm, uint16_t flags) {
  if (!settings.historyEnabled) return;
  char buf[96];
  uint32_t sec = millis() / 1000UL;
  float p = valid ? percent : -1.0f;
  float d = valid ? distanceCm : -1.0f;
  snprintf(buf, sizeof(buf), "%lu,%lu,%.2f,%u,%.1f,%u",
           (unsigned long)(++historySeq), (unsigned long)sec,
           p, (unsigned)litres, d, (unsigned)flags);
  if (appendCsvLine(HISTORY_FILE, String(buf))) historyLineCount++;

  uint32_t maxInterval = settings.historyIntervalSec;
  uint32_t maxLines = ((uint32_t)settings.historyRetentionDays * 86400UL) / maxInterval;
  if (maxLines < 100) maxLines = 100;
  if (historyLineCount > maxLines + 20) {
    compactCsv(HISTORY_FILE, maxLines);
    historyLineCount = maxLines;
  }
}

void serviceHistory() {
  if (!settings.historyEnabled) return;
  uint32_t intervalMs = (uint32_t)settings.historyIntervalSec * 1000UL;
  if (historyLastSampleMs != 0 &&
      (uint32_t)(millis() - historyLastSampleMs) < intervalMs) return;
  historyLastSampleMs = millis();

  bool valid = computeOnline() && haveValidWater;
  appendHistorySample(valid,
                      valid ? lastValidPercent : 0.0f,
                      valid ? lastValidLitres : 0,
                      valid ? lastValidDistanceCm : 0.0f,
                      lastFlags);
}

void logEvent(uint8_t code, float value) {
  if (code >= 16) return;
  uint32_t now = millis();
  if (lastEventLogMs[code] != 0 && (uint32_t)(now - lastEventLogMs[code]) < 30000UL) return;
  lastEventLogMs[code] = now;
  char buf[64];
  snprintf(buf, sizeof(buf), "%lu,%lu,%u,%.1f",
           (unsigned long)(++eventSeq), (unsigned long)(now / 1000UL),
           (unsigned)code, value);
  if (appendCsvLine(EVENTS_FILE, String(buf)) && (eventSeq % 100UL) == 0) {
    compactCsv(EVENTS_FILE, EVENTS_MAX_LINES);
  }
}

String buildHistoryJson() {
  String j;
  j.reserve(2400);
  j = "{\"intervalSec\":";
  j += String((unsigned)settings.historyIntervalSec);
  j += ",\"retentionDays\":";
  j += String((unsigned)settings.historyRetentionDays);
  j += ",\"count\":";
  j += String((unsigned long)historyLineCount);
  j += ",\"seq\":";
  j += String((unsigned long)historySeq);
  j += ",\"points\":[";

  File f = LittleFS.open(HISTORY_FILE, "r");
  if (f) {
    uint32_t total = 0;
    while (f.available()) {
      String line = f.readStringUntil('\n');
      line.trim();
      if (line.length()) total++;
    }
    f.seek(0);
    uint32_t stride = 1;
    if (total > HISTORY_MAX_POINTS_RETURNED) {
      stride = (total + HISTORY_MAX_POINTS_RETURNED - 1) / HISTORY_MAX_POINTS_RETURNED;
    }
    uint32_t idx = 0;
    bool first = true;
    while (f.available()) {
      String line = f.readStringUntil('\n');
      line.trim();
      if (!line.length()) continue;
      bool include = (idx % stride == 0) || (idx + 1 == total);
      idx++;
      if (!include) continue;

      unsigned long seq = 0, sec = 0, litres = 0, flags = 0;
      float p = -1.0f, d = -1.0f;
      int n = sscanf(line.c_str(), "%lu,%lu,%f,%lu,%f,%lu", &seq, &sec, &p, &litres, &d, &flags);
      if (n < 6) continue;
      if (!first) j += ',';
      first = false;
      uint32_t ago = 0;
      if (historySeq >= seq) ago = (uint32_t)(historySeq - seq) * settings.historyIntervalSec;
      j += "{\"t\":"; j += String(seq);
      j += ",\"ago\":"; j += String((unsigned long)ago);
      j += ",\"p\":"; j += String(p, 2);
      j += ",\"l\":"; j += String(litres);
      j += ",\"d\":"; j += String(d, 1);
      j += ",\"f\":"; j += String(flags);
      j += '}';
    }
    f.close();
  }
  j += "]}";
  return j;
}

String buildEventsJson() {
  String j;
  j.reserve(1800);
  j = "{\"events\":[";
  File f = LittleFS.open(EVENTS_FILE, "r");
  if (f) {
    const uint32_t maxReturn = 300;
    uint32_t total = 0;
    while (f.available()) {
      String line = f.readStringUntil('\n');
      line.trim();
      if (line.length()) total++;
    }
    f.seek(0);
    uint32_t skip = total > maxReturn ? total - maxReturn : 0;
    uint32_t idx = 0;
    bool first = true;
    while (f.available()) {
      String line = f.readStringUntil('\n');
      line.trim();
      if (!line.length()) continue;
      if (idx++ < skip) continue;
      unsigned long seq = 0, sec = 0, code = 0;
      float value = 0.0f;
      if (sscanf(line.c_str(), "%lu,%lu,%lu,%f", &seq, &sec, &code, &value) != 4) continue;
      if (!first) j += ',';
      first = false;
      j += "{\"t\":"; j += String(seq);
      j += ",\"sec\":"; j += String(sec);
      j += ",\"code\":"; j += String(code);
      j += ",\"v\":"; j += String(value, 1);
      j += '}';
    }
    f.close();
  }
  j += "]}";
  return j;
}

bool verifyAdmin() {
  // Local dashboard: no passcode / session gate.
  return true;
}

void requireAdminOrFail() {
  if (!verifyAdmin()) sendApiError(401, "admin login required");
}


/* ==========================================================================
   SAFE OUTPUT HELPERS
   ========================================================================== */

void writeRelayPin(uint8_t pin, bool on) {
  bool level = RELAY_ACTIVE_HIGH ? on : !on;
  digitalWrite(pin, level ? HIGH : LOW);
}

void writeRfPin(uint8_t pin, bool pressed) {
  bool level = RF_ACTIVE_HIGH ? pressed : !pressed;
  digitalWrite(pin, level ? HIGH : LOW);
}

void writeIndicatorPin(uint8_t pin, bool on) {
  bool level = IND_ACTIVE_HIGH ? on : !on;
  digitalWrite(pin, level ? HIGH : LOW);
}

void setBuzzerOutput(bool on) {
  // Active buzzer (e.g. TMB12A05): GPIO13 -> 1k -> NPN base, emitter GND,
  // collector -> buzzer(-), buzzer(+) -> +5V. HIGH on GPIO turns NPN on => beep.
  buzzerOutputOn = on;   // the RED LED mirrors this so it blinks with the beeps
  pinMode(PIN_BUZZER, OUTPUT);
  noTone(PIN_BUZZER);
  if (!BUZZER_IS_ACTIVE) {
    digitalWrite(PIN_BUZZER, BUZZER_ACTIVE_HIGH ? LOW : HIGH);
    if (on) tone(PIN_BUZZER, 2700);
    else noTone(PIN_BUZZER);
    return;
  }
  digitalWrite(PIN_BUZZER, (BUZZER_ACTIVE_HIGH == on) ? HIGH : LOW);
}

void initSafeOutputs() {
  // Relay pins first: force the INACTIVE level before making them outputs.
  digitalWrite(PIN_RELAY1, RELAY_ACTIVE_HIGH ? LOW : HIGH);
  digitalWrite(PIN_RELAY2, RELAY_ACTIVE_HIGH ? LOW : HIGH);
  pinMode(PIN_RELAY1, OUTPUT);
  pinMode(PIN_RELAY2, OUTPUT);
  writeRelayPin(PIN_RELAY1, false);
  writeRelayPin(PIN_RELAY2, false);

  // RF remote switching outputs: released.
  digitalWrite(PIN_RF_START, RF_ACTIVE_HIGH ? LOW : HIGH);
  digitalWrite(PIN_RF_STOP, RF_ACTIVE_HIGH ? LOW : HIGH);
  pinMode(PIN_RF_START, OUTPUT);
  pinMode(PIN_RF_STOP, OUTPUT);
  writeRfPin(PIN_RF_START, false);
  writeRfPin(PIN_RF_STOP, false);

  // Indicators off.
  digitalWrite(PIN_IND_BLUE, IND_ACTIVE_HIGH ? LOW : HIGH);
  digitalWrite(PIN_IND_RED, IND_ACTIVE_HIGH ? LOW : HIGH);
  pinMode(PIN_IND_BLUE, OUTPUT);
  pinMode(PIN_IND_RED, OUTPUT);
  writeIndicatorPin(PIN_IND_BLUE, false);
  writeIndicatorPin(PIN_IND_RED, false);

  // Buzzer off (GPIO13 -> 1k -> NPN base).
  noTone(PIN_BUZZER);
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, BUZZER_ACTIVE_HIGH ? LOW : HIGH);
  setBuzzerOutput(false);

  // Buzzer-stop button, active low, internal pull-up.
  pinMode(PIN_BTN_BUZZER_STOP, INPUT_PULLUP);
  buttonLastReading = digitalRead(PIN_BTN_BUZZER_STOP);
  buttonStableState = buttonLastReading;
  buttonLastChangeMs = millis();
}

/* ==========================================================================
   WATER MODEL / LINK STATE
   ========================================================================== */

bool computeLinkOnline() {
  if (lastAnyRxMs == 0) return false;
  return (uint32_t)(millis() - lastAnyRxMs) <= LINK_TIMEOUT_MS;
}

bool computeOnline() {
  if (!haveValidWater || !lastPacketValid) return false;
  return (uint32_t)(millis() - lastValidRxMs) <= LINK_TIMEOUT_MS;
}

/* ==========================================================================
   BUZZER STATE MACHINE
   ========================================================================== */

const char *buzzerStateName() {
  if (buzzerTesting)  return "TESTING";
  if (buzzerAlerting) return "ALERTING";
  if (!buzzerArmed)   return "SILENCED";
  return "READY";
}

void stopBuzzerForLinkLoss() {
  // Keep manual/test beep independent of ESP-NOW/water link state.
  // Only stop automatic full-tank alert when water data is no longer valid.
  if (buzzerAlerting) {
    buzzerAlerting = false;
    buzzerArmed = false;      // re-arm only after valid level < 92 %
    setBuzzerOutput(false);
  }
}

// One short beep when the low-water RED LED blink rate changes. It never starts
// the repeating full-tank alert; serviceBuzzer() times the single pulse and
// releases the buzzer when it is over.
void triggerWarnBeep() {
  if (!settings.buzzerEnabled) return;
  if (buzzerAlerting || buzzerTesting) return;   // don't disturb an active alert/test
  uint32_t now = millis();
  if (warnBeepActive || (uint32_t)(now - warnBeepLastMs) < WARN_BEEP_GAP_MS) return;
  warnBeepActive = true;
  warnBeepStartMs = now;
  warnBeepLastMs = now;
  setBuzzerOutput(true);
}

void manualStopBuzzer() {
  bool wasActive = buzzerAlerting || buzzerTesting;
  warnBeepActive = false;
  buzzerTesting = false;
  if (buzzerAlerting) {
    buzzerAlerting = false;
    buzzerArmed = false;      // re-arms only after the level falls below 92 %
  }
  setBuzzerOutput(false);
  if (wasActive) DBGLN("[B] Buzzer stopped by user");
}

void startBuzzerAlert() {
  warnBeepActive = false;
  buzzerTesting = false;
  buzzerAlerting = true;
  buzzerArmed = false;
  buzzerStartMs = millis();
  fullConfirmCount = 0;
  DBGLN("[B] FULL TANK: buzzer alert started");
}

void startBuzzerTest() {
  warnBeepActive = false;
  buzzerAlerting = false;
  buzzerTesting = true;
  buzzerTestStartMs = millis();
  setBuzzerOutput(true); // immediate audible feedback
  DBG("[B] Buzzer test started (%lu s)\n", (unsigned long)(BUZZER_TEST_MS / 1000UL));
}

void updateBuzzerFromWater(float p, bool onlineNow) {
  if (buzzerTesting) return;
  if (!onlineNow) return;
  if (!settings.buzzerEnabled) {
    if (buzzerAlerting) {
      buzzerAlerting = false;
      setBuzzerOutput(false);
    }
    buzzerArmed = true;
    fullConfirmCount = 0;
    return;
  }

  if (p < settings.buzzerRearmPercent) {
    if (buzzerAlerting) {
      buzzerAlerting = false;
      setBuzzerOutput(false);
    }
    if (!buzzerArmed) DBG("[B] Buzzer re-armed (level < %.1f%%)\n", settings.buzzerRearmPercent);
    buzzerArmed = true;
    fullConfirmCount = 0;
    return;
  }

  if (buzzerArmed && p >= settings.buzzerFullPercent) {
    if (fullConfirmCount < 255) fullConfirmCount++;
    if (fullConfirmCount >= settings.buzzerConfirmReadings && !buzzerAlerting) {
      startBuzzerAlert();
    }
  } else if (p < settings.buzzerFullPercent) {
    fullConfirmCount = 0;
  }
}

void serviceBuzzer() {
  // A low-water warning rate change gets exactly one short beep. It has
  // priority over the "silent" idle path but yields to a real alert/test.
  if (warnBeepActive && !buzzerAlerting && !buzzerTesting) {
    if ((uint32_t)(millis() - warnBeepStartMs) >= WARN_BEEP_MS) {
      warnBeepActive = false;
      setBuzzerOutput(false);
    } else {
      setBuzzerOutput(true);
      return;
    }
  } else if (warnBeepActive) {
    warnBeepActive = false;   // an alert or test took over
  }

  if (buzzerTesting) {
    uint32_t testElapsed = millis() - buzzerTestStartMs;
    if (testElapsed >= BUZZER_TEST_MS) {
      buzzerTesting = false;
      setBuzzerOutput(false);
      DBGLN("[B] Buzzer test finished");
      return;
    }
    uint32_t testPhase = testElapsed % settings.buzzerBeepPeriodMs;
    setBuzzerOutput(testPhase < settings.buzzerBeepOnMs);
    return;
  }

  if (!buzzerAlerting) {
    setBuzzerOutput(false);
    return;
  }

  uint32_t elapsed = millis() - buzzerStartMs;
  if (elapsed >= settings.buzzerDurationMs) {
    buzzerAlerting = false;
    buzzerArmed = false;
    setBuzzerOutput(false);
    DBG("[B] Buzzer alert timed out after %lu s\n",
        (unsigned long)(settings.buzzerDurationMs / 1000UL));
    return;
  }

  uint32_t phase = elapsed % settings.buzzerBeepPeriodMs;
  setBuzzerOutput(phase < settings.buzzerBeepOnMs);
}

/* ==========================================================================
   RELAY 1 / MIRROR LIGHT / RELAY 2
   ========================================================================== */

void applyRelay1() {
  bool desired = mirrorOverride ? true : autoRelay1On;
  writeRelayPin(PIN_RELAY1, desired);
  relay1On = desired;
}

void applyRelay2() {
  writeRelayPin(PIN_RELAY2, relay2On);
}

void toggleMirrorOverride() {
  mirrorOverride = !mirrorOverride;
  autoBlocked = false;
  if (!mirrorOverride) autoRelay1On = personDetected;
  applyRelay1();
  DBG("[B] Mirror manual override %s\n", mirrorOverride ? "ON" : "OFF (auto)");
}

void setMirrorRequest(bool on) {
  if (on) {
    mirrorOverride = true;
    autoBlocked = false;
  } else {
    mirrorOverride = false;
    autoBlocked = true;
    autoRelay1On = false;
  }
  applyRelay1();
  DBG("[B] Mirror request %s (override=%s)\n",
      on ? "ON" : "OFF", mirrorOverride ? "ON" : "OFF");
}

/* ==========================================================================
   HC-SR04 (object detection for Relay 1)
   ========================================================================== */

void IRAM_ATTR hcEchoISR() {
  uint32_t now = micros();
  if (digitalRead(PIN_HCSR_ECHO)) {
    hcRiseUs = now;
    hcEchoActive = true;
    hcEchoComplete = false;
  } else if (hcEchoActive) {
    hcFallUs = now;
    hcEchoActive = false;
    hcEchoComplete = true;
  }
}

// Median of the valid echoes in the window. Also returns a robust spread (the
// range of the middle values, ignoring one outlier on each side) which is
// reported as a diagnostic; the trust decision itself uses direction reversals
// (see countHcReversals()).
float medianOfValidHc(float *spreadOut) {
  float vals[HC_FILTER_SAMPLES];
  uint8_t n = 0;
  for (uint8_t i = 0; i < HC_FILTER_SAMPLES; i++) {
    if (hcRingValid[i]) vals[n++] = hcRing[i];
  }
  if (spreadOut) *spreadOut = 0.0f;
  if (n == 0) return -1.0f;

  for (uint8_t i = 1; i < n; i++) {
    float key = vals[i];
    int8_t j = (int8_t)i - 1;
    while (j >= 0 && vals[j] > key) {
      vals[j + 1] = vals[j];
      j--;
    }
    vals[j + 1] = key;
  }

  if (spreadOut) {
    if (n >= 4)      *spreadOut = vals[n - 2] - vals[1];  // ignore min & max
    else if (n >= 2) *spreadOut = vals[n - 1] - vals[0];
  }

  if (n & 1) return vals[n / 2];
  return (vals[n / 2 - 1] + vals[n / 2]) * 0.5f;
}

// Count how many times the reading changes direction across the window (oldest
// -> newest, skipping dropped echoes). A person walking in, or standing still,
// changes in one direction or not at all (0 reversals); the flicker/noise that
// used to trip the mirror changes direction again and again (many reversals).
uint8_t countHcReversals() {
  int8_t  dir = 0;
  uint8_t reversals = 0;
  float   prev = 0.0f;
  bool    havePrev = false;
  for (uint8_t i = 0; i < HC_FILTER_SAMPLES; i++) {
    uint8_t idx = (uint8_t)((hcRingHead + i) % HC_FILTER_SAMPLES);
    if (!hcRingValid[idx]) continue;
    float v = hcRing[idx];
    if (havePrev) {
      float d = v - prev;
      if (fabsf(d) >= HC_REVERSAL_CM) {
        int8_t nd = (d > 0.0f) ? 1 : -1;
        if (dir != 0 && nd != dir) reversals++;
        dir = nd;
      }
    }
    prev = v;
    havePrev = true;
  }
  return reversals;
}

void pushHcSample(float cm, bool valid) {
  // Keep a sliding window of the last few echoes. A sample with no echo simply
  // marks its slot invalid; it does NOT wipe the whole window (a single dropped
  // echo should not blind the sensor). Do NOT switch the relay off here -
  // updateAutoRelay1() applies the 1 s off-delay.
  uint8_t head = hcRingHead;
  if (hcRingValid[head]) hcRingValidCount--;
  hcRing[head] = cm;
  hcRingValid[head] = valid;
  if (valid) hcRingValidCount++;
  hcRingHead = (head + 1) % HC_FILTER_SAMPLES;

  // Not enough valid echoes yet -> no trustworthy distance.
  if (hcRingValidCount < HC_MIN_VALID_SAMPLES) {
    hcValid = false;
    hcStableNow = false;
    hcPrevTrusted = false;
    hcNearSinceMs = 0;
    hcFarSinceMs = millis();
    hcNearRun = 0;
    hcNewSample = true;
    return;
  }

  float spread = 0.0f;
  float med = medianOfValidHc(&spread);
  hcSpreadCm = spread;
  if (med < 0.0f) {
    hcValid = false;
    hcStableNow = false;
    hcPrevTrusted = false;
    hcNewSample = true;
    return;
  }

  // STABILITY GATE: a smooth echo (person walking in, or standing still) is
  // trusted; a flickering one is not. Untrusted readings still update the
  // displayed/learned distance, but they are never used for detection, so the
  // flicker that used to turn the mirror on by itself is ignored.
  hcReversals = countHcReversals();
  hcStableNow = (hcReversals <= HC_MAX_REVERSALS);

  float prevCm = hcDistanceCm;
  bool  hadPrev = haveHcReading && hcPrevTrusted;
  hcDistanceCm = med;
  hcValid = true;
  haveHcReading = true;
  hcPrevTrusted = hcStableNow;
  lastValidHcMs = millis();
  hcNewSample = true;

  // A real person approaching the mirror produces readings that get steadily
  // closer. Count each approach step: a small/static object gives at most one
  // step (the moment it appears) while a walking person gives several, so only
  // a big approaching object can reach HC_CLOSE_STEPS. Only TRUSTED readings
  // are chained, so flicker cannot manufacture approach steps.
  if (hadPrev && hcStableNow && med <= prevCm - HC_CLOSE_STEP_CM) {
    if (hcClosingSteps < 255) hcClosingSteps++;
  }
}

void startHcSample() {
  noInterrupts();
  hcEchoComplete = false;
  hcEchoActive = false;
  interrupts();

  digitalWrite(PIN_HCSR_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_HCSR_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_HCSR_TRIG, LOW);

  hcWaitDeadlineUs = micros() + HC_ECHO_TIMEOUT_US;
  hcWaiting = true;
}

void serviceHcSensor() {
  uint32_t now = millis();
  if (!settings.mirrorEnabled) {
    hcValid = false;
    hcWaiting = false;
    return;
  }

  if (hcWaiting) {
    bool done = false;
    bool valid = false;
    float cm = 0.0f;

    if (hcEchoComplete) {
      noInterrupts();
      uint32_t rise = hcRiseUs;
      uint32_t fall = hcFallUs;
      hcEchoComplete = false;
      interrupts();

      uint32_t width = fall - rise;
      hcLastEchoUs = width;
      hcLastRawCm = (float)width * SOUND_CM_PER_US * 0.5f;
      hcHaveRaw = true;
      if (width >= HC_MIN_ECHO_US && width <= HC_MAX_ECHO_US) {
        cm = hcLastRawCm;
        valid = (cm >= HC_MIN_VALID_CM && cm <= 400.0f);
      }
      done = true;
    } else if ((int32_t)(micros() - hcWaitDeadlineUs) >= 0) {
      // Timeout: no echo returned at all.
      hcLastEchoUs = 0;
      hcLastRawCm = 0.0f;
      hcHaveRaw = true;
      done = true;
    }

    if (done) {
      pushHcSample(cm, valid);
      hcWaiting = false;
      hcNextSampleMs = millis() + HC_SAMPLE_PERIOD_MS;
    }
    return;
  }

  if ((int32_t)(now - hcNextSampleMs) >= 0) {
    startHcSample();
  }
}

// Print one diagnostic line per HC_DEBUG_EVERY samples so the whole HC-SR04
// pipeline can be watched on the serial monitor (115200 baud). This is the main
// tool for tuning the mirror detection on real hardware.
void logHcDiag() {
  if (!hcNewSample) return;
  hcNewSample = false;

  // Record every sample for the live /hc web page (not decimated).
  HcLogEntry &e = hcLog[hcLogHead];
  e.ms = millis();
  e.rawCm = hcHaveRaw ? hcLastRawCm : -1.0f;
  e.distCm = hcDistanceCm;
  e.baseCm = hcBaselineCm;
  e.flags = (uint8_t)((hcValid ? 0x01 : 0) | (mirrorApproachNow ? 0x02 : 0) |
                      (mirrorNearNow ? 0x04 : 0) | (personDetected ? 0x08 : 0) |
                      (relay1On ? 0x10 : 0) | (hcStableNow ? 0x20 : 0));
  e.steps = hcClosingSteps;
  e.run = hcNearRun;
  hcLogHead = (hcLogHead + 1) % HC_LOG_N;
  if (hcLogCount < HC_LOG_N) hcLogCount++;

  if (++hcDebugCount < HC_DEBUG_EVERY) return;
  hcDebugCount = 0;
  DBG("[B] HC raw=%luus rawcm=%.1f dist=%.1f valid=%d stable=%d rev=%u spread=%.1f base=%.1f "
      "appr=%d near=%d steps=%u run=%u warm=%d person=%d relay1=%d\n",
      (unsigned long)hcLastEchoUs,
      hcHaveRaw ? hcLastRawCm : -1.0f,
      hcDistanceCm, hcValid ? 1 : 0, hcStableNow ? 1 : 0, (unsigned)hcReversals,
      hcSpreadCm, hcBaselineCm,
      mirrorApproachNow ? 1 : 0, mirrorNearNow ? 1 : 0,
      (unsigned)hcClosingSteps, (unsigned)hcNearRun,
      mirrorWarmupNow ? 1 : 0, personDetected ? 1 : 0, relay1On ? 1 : 0);
}

void updateAutoRelay1() {
  uint32_t now = millis();

  if (!settings.mirrorEnabled) {
    personDetected = false;
    autoRelay1On = false;
    autoRelay1OnSinceMs = 0;
    hcNearSinceMs = 0;
    hcFarSinceMs = 0;
    personClearSinceMs = 0;
    hcNearRun = 0;
    hcClosingSteps = 0;
    hcStableCount = 0;
    hcWarmupStartMs = now;      // restart the warm-up when the mirror is re-enabled
    mirrorApproachNow = false;
    mirrorNearNow = false;
    mirrorWarmupNow = true;
    applyRelay1();
    logHcDiag();
    return;
  }

  // Learn the resting background distance so a static echo (floor, wall,
  // reflections, or a small object that is simply there) is never mistaken for
  // a person. The background is only allowed to move while the reading is
  // STABLE and TRUSTED, and it may move in EITHER direction - this is what
  // stops a wrong background value (e.g. one learned too far during boot) from
  // turning the mirror on by itself forever. It is frozen while a person is
  // confirmed.
  if (hcValid && hcStableNow && !personDetected) {
    if (fabsf(hcDistanceCm - hcLastMedianCm) <= HC_STABLE_STEP_CM) {
      if (hcStableCount < 255) hcStableCount++;
    } else {
      hcStableCount = 0;
    }
    if (hcBaselineCm <= 0.0f) {
      hcBaselineCm = hcDistanceCm;
    } else if (hcStableCount >= HC_STABLE_SAMPLES) {
      hcBaselineCm += (hcDistanceCm - hcBaselineCm) * HC_BASELINE_ALPHA;
    }
  }
  hcLastMedianCm = hcDistanceCm;

  // A person must be clearly closer than the background, not just below the
  // fixed on-threshold, otherwise ambient readings hovering around the
  // threshold would keep triggering detection. Only SMOOTH (trusted) readings
  // may raise the mirror, so the empty-room flicker is ignored entirely.
  bool trusted  = hcValid && hcStableNow;
  bool approach = trusted && ((hcBaselineCm <= 0.0f) ||
                  (hcDistanceCm < hcBaselineCm - HC_NEAR_DROP_CM));
  bool nearNow  = trusted && approach && (hcDistanceCm < settings.mirrorOnCm);

  mirrorApproachNow = approach;
  mirrorNearNow = nearNow;

  // Warm-up: right after boot (or after the mirror is re-enabled) the readings
  // are still settling. Keep learning the background but do NOT detect, and
  // drop any approach history so a settling ramp cannot look like a person.
  mirrorWarmupNow = (uint32_t)(now - hcWarmupStartMs) < HC_WARMUP_MS;
  if (mirrorWarmupNow) {
    hcNearSinceMs = 0;
    hcFarSinceMs = 0;
    personClearSinceMs = 0;
    hcNearRun = 0;
    hcClosingSteps = 0;
    personDetected = false;
    autoRelay1On = false;
    applyRelay1();
    logHcDiag();
    return;
  }

  // Forget the approach as soon as the reading returns to the background (or
  // stops being trustworthy), so every detection needs a fresh approach from
  // the background.
  if (!trusted || hcDistanceCm >= hcBaselineCm - HC_BASELINE_BAND_CM) {
    hcClosingSteps = 0;
  }

  // Detect a person on/off. When the person leaves (far reading or a lost
  // echo), Relay 1 stays on for HC_OFF_DELAY_MS (1 s) before it is switched
  // off. Re-detection during that window cancels the pending off.
  if (!hcValid) {
    hcNearSinceMs = 0;
    hcFarSinceMs = 0;
    hcNearRun = 0;
    if (personDetected) {
      if (personClearSinceMs == 0) personClearSinceMs = now;
      if ((uint32_t)(now - personClearSinceMs) >= HC_OFF_DELAY_MS) {
        personDetected = false;
        personClearSinceMs = 0;
        logEvent(9, hcDistanceCm);
        DBG("[B] Person cleared after sensor dropout (1 s hold)\n");
      }
    }
  } else if (nearNow) {
    hcFarSinceMs = 0;
    personClearSinceMs = 0;               // person is back: cancel off-delay
    if (hcNearRun < 255) hcNearRun++;
    if (hcNearSinceMs == 0) hcNearSinceMs = now;
    if (!personDetected) {
      // IMMEDIATE: the first trusted reading inside the on-distance lights the
      // mirror at once - no confirm delay.
      personDetected = true;
      DBG("[B] Person detected immediately (%.1f cm, background %.1f cm)\n",
          hcDistanceCm, hcBaselineCm);
    }
  } else if (approach && hcDistanceCm <= settings.mirrorOffCm) {
    // Still clearly closer than the background (hysteresis band): keep the
    // current state and cancel any pending turn-off.
    hcNearSinceMs = 0;
    hcNearRun = 0;
    personClearSinceMs = 0;
  } else {
    // Not clearly a person: background-level reading or beyond the off
    // distance. Start / continue the off-delay.
    hcNearSinceMs = 0;
    hcNearRun = 0;
    hcFarSinceMs = now;
    if (personDetected) {
      if (personClearSinceMs == 0) personClearSinceMs = now;
      if ((uint32_t)(now - personClearSinceMs) >= HC_OFF_DELAY_MS) {
        personDetected = false;
        personClearSinceMs = 0;
        DBG("[B] Person clear - mirror off after 1 s (%.1f cm)\n", hcDistanceCm);
      }
    }
  }

  if (mirrorOverride) {
    autoRelay1On = personDetected;
  } else if (autoBlocked) {
    autoRelay1On = false;
    if (!personDetected) {
      autoBlocked = false;
      DBG("[B] Auto mirror re-enabled after clear\n");
    }
  } else {
    autoRelay1On = personDetected;
  }

  if (!mirrorOverride) {
    if (autoRelay1On) {
      if (autoRelay1OnSinceMs == 0) autoRelay1OnSinceMs = now;
      if (settings.mirrorMaxOnMinutes > 0 &&
          (uint32_t)(now - autoRelay1OnSinceMs) >=
              (uint32_t)settings.mirrorMaxOnMinutes * 60000UL) {
        autoRelay1On = false;
        autoBlocked = true;
        autoRelay1OnSinceMs = 0;
        logEvent(8, 0);
        DBGLN("[B] Mirror auto-on time limit reached");
      }
    } else {
      autoRelay1OnSinceMs = 0;
    }
  } else {
    autoRelay1OnSinceMs = 0;
  }

  applyRelay1();
  logHcDiag();
}

/* ==========================================================================
   RF MOTOR MOMENTARY CONTROL
   ========================================================================== */

void releaseMotorOutput(bool startChannel) {
  if (startChannel) {
    if (motorStartPressed) {
      motorStartPressed = false;
      writeRfPin(PIN_RF_START, false);
      DBGLN("[B] RF START released");
    }
  } else {
    if (motorStopPressed) {
      motorStopPressed = false;
      writeRfPin(PIN_RF_STOP, false);
      DBGLN("[B] RF STOP released");
    }
  }
}

void pressMotor(bool startChannel) {
  if (startChannel) {
    if (motorStartPressed) return;   // do not restart auto-release timer
    releaseMotorOutput(false);       // arbitration: release STOP first
    motorStartPressed = true;
    motorStartMs = millis();
    writeRfPin(PIN_RF_START, true);
    DBGLN("[B] RF START pressed");
  } else {
    if (motorStopPressed) return;
    releaseMotorOutput(true);        // arbitration: release START first
    motorStopPressed = true;
    motorStopMs = millis();
    writeRfPin(PIN_RF_STOP, true);
    DBGLN("[B] RF STOP pressed");
  }
}

void serviceAutoMotor() {
  uint32_t now = millis();

  // --- Finish/advance an in-progress auto-OFF pulse sequence ---
  if (autoOffPulseHigh) {
    if ((uint32_t)(now - (autoOffPulseReleaseMs - AUTO_OFF_PULSE_HOLD_MS)) >= AUTO_OFF_PULSE_HOLD_MS) {
      writeRfPin(PIN_RF_STOP, false);
      motorStopPressed = false;
      autoOffPulseHigh = false;
      autoOffNextPulseMs = now + AUTO_OFF_PULSE_GAP_MS;
      DBG("[B] Auto-OFF pulse released (%u remaining)\n", (unsigned)autoOffPulsesLeft);
    }
    return;
  }
  if (autoOffPulsesLeft > 0) {
    if ((int32_t)(now - autoOffNextPulseMs) >= 0) {
      releaseMotorOutput(true);   // never hold START and STOP together
      writeRfPin(PIN_RF_STOP, true);
      motorStopPressed = true;
      motorStopMs = now;
      autoOffPulseHigh = true;
      autoOffPulseReleaseMs = now + AUTO_OFF_PULSE_HOLD_MS;
      autoOffPulsesLeft--;
      DBG("[B] Auto-OFF pulse start (%u remaining after this)\n", (unsigned)autoOffPulsesLeft);
    }
    return;
  }

  if (!haveValidWater || !computeOnline()) return;

  float pct = lastValidPercent;
  uint16_t litres = lastValidLitres;

  // --- AUTO-ON: low level -> press START, retry every N minutes until litres rise ---
  if (settings.autoOnEnabled) {
    if (!autoMotorCycleArmed && !autoMotorFillingWait && pct <= settings.autoOnPercent) {
      autoMotorCycleArmed = true;    // only ESP32-triggered cycles may auto-off
      autoMotorFillingWait = true;
      autoMotorOnRefLitres = litres;
      autoMotorLastOnMs = 0;         // force immediate press below
      DBG("[B] Auto motor: level %.1f%% <= %.1f%% -> start cycle\n", pct, settings.autoOnPercent);
    }

    if (autoMotorFillingWait) {
      // Water is actually flowing when litres increase since the last ON press.
      if (litres > autoMotorOnRefLitres) {
        autoMotorFillingWait = false;
        DBG("[B] Auto motor: litres rising (%u > %u) -> pump confirmed running\n",
            (unsigned)litres, (unsigned)autoMotorOnRefLitres);
      } else {
        bool due = (autoMotorLastOnMs == 0) ||
                   ((uint32_t)(now - autoMotorLastOnMs) >= settings.autoOnRetryMs);
        if (due) {
          autoMotorLastOnMs = now;
          autoMotorOnRefLitres = litres;   // compare against this press
          releaseMotorOutput(false);
          pressMotor(true);                // 4 s hold (existing safety release applies)
          DBG("[B] Auto motor: pressed START (retry %lu min), pct=%.1f%% litres=%u\n",
              (unsigned long)(settings.autoOnRetryMs / 60000UL), pct, (unsigned)litres);
        }
      }
    }
  } else {
    autoMotorFillingWait = false;   // disabled: stop retrying (keep armed state as-is)
  }

  // --- AUTO-OFF: only when ESP32 started this cycle ---
  if (settings.autoOffEnabled && autoMotorCycleArmed && !autoMotorFillingWait) {
    if (pct >= settings.autoOffPercent) {
      autoMotorCycleArmed = false;
      autoOffPulsesLeft = AUTO_OFF_PULSE_COUNT;
      autoOffNextPulseMs = now;    // first pulse immediately
      autoOffPulseHigh = false;
      DBG("[B] Auto motor: level %.1f%% >= %.1f%% -> STOP x%u\n",
          pct, settings.autoOffPercent, (unsigned)AUTO_OFF_PULSE_COUNT);
    }
  }

  // If auto-off disabled, disarm once we've reached the off threshold so the
  // cycle doesn't linger forever.
  if (!settings.autoOffEnabled && autoMotorCycleArmed && !autoMotorFillingWait &&
      pct >= settings.autoOffPercent) {
    autoMotorCycleArmed = false;
  }
}

void serviceMotorSafety() {
  if (motorStartPressed &&
      (uint32_t)(millis() - motorStartMs) >= MOTOR_MAX_PRESS_MS) {
    DBGLN("[B] RF START auto-released (safety timeout)");
    releaseMotorOutput(true);
  }
  if (motorStopPressed &&
      (uint32_t)(millis() - motorStopMs) >= MOTOR_MAX_PRESS_MS) {
    DBGLN("[B] RF STOP auto-released (safety timeout)");
    releaseMotorOutput(false);
  }
  // Defensive arbitration: never allow both channels latched.
  if (motorStartPressed && motorStopPressed) {
    releaseMotorOutput(true);
    releaseMotorOutput(false);
  }
}

uint32_t motorRemainingMs(bool startChannel) {
  bool pressed = startChannel ? motorStartPressed : motorStopPressed;
  if (!pressed) return 0;
  uint32_t started = startChannel ? motorStartMs : motorStopMs;
  uint32_t elapsed = millis() - started;
  return (elapsed >= MOTOR_MAX_PRESS_MS) ? 0 : (MOTOR_MAX_PRESS_MS - elapsed);
}

/* ==========================================================================
   INDICATORS / LINK SERVICE
   ========================================================================== */

// Blink timing (on/off ms) for a low-water warning band. Returns false for the
// bands that are not a blink (0 = none, 5 = solid).
bool redWarnTiming(uint8_t band, uint32_t &onMs, uint32_t &offMs) {
  switch (band) {
    case 25: onMs = 1000; offMs = 300; return true;   // slow  : 1 s on / 0.3 s off
    case 20: onMs = 500;  offMs = 200; return true;   // faster
    case 15: onMs = 300;  offMs = 150; return true;   // faster still
    case 10: onMs = 150;  offMs = 100; return true;   // very fast
    default: onMs = 0;    offMs = 0;   return false;
  }
}

// Low-water RED LED warning pattern. Returns true while the LED should be on.
// The band is derived from the level; each drop in band blinks faster, and at
// or below RED_SOLID_PCT the LED is simply held on. The blink phase restarts
// whenever the band changes so the transition looks clean, and one short beep
// confirms each change of blink rate.
bool lowLevelRedPattern() {
  if (!haveValidWater || !computeOnline()) {
    redWarnBand = 0;
    return false;
  }

  float p = lastValidPercent;
  uint8_t band;
  if      (p <= RED_SOLID_PCT)    band = 5;
  else if (p <  RED_WARN_10_PCT)  band = 10;
  else if (p <  RED_WARN_15_PCT)  band = 15;
  else if (p <  RED_WARN_20_PCT)  band = 20;
  else if (p <  RED_WARN_25_PCT)  band = 25;
  else                            band = 0;

  uint32_t now = millis();
  if (band != redWarnBand) {
    redWarnBand = band;
    redWarnBandStartMs = now;
    if (band != 0) triggerWarnBeep();   // single beep on every rate change
  }
  if (band == 0) return false;
  if (band == 5) return true;   // <= 5 %: solid glow

  uint32_t onMs, offMs;
  redWarnTiming(band, onMs, offMs);
  uint32_t period = onMs + offMs;
  return ((now - redWarnBandStartMs) % period) < onMs;
}

void updateIndicators(bool linkOnlineNow) {
  // BLUE LED: steady ON while the level is gradually filling (see
  // serviceFillDetect). RED LED: blinks in sync with the buzzer beeps and also
  // warns with a level-dependent blink when the tank is low.
  bool blue = indBlueTestOn || (linkOnlineNow && fillingActive);
  bool warn = lowLevelRedPattern();
  bool red  = indRedTestOn  || buzzerOutputOn || warn;
  if (blue != prevBlue) {
    writeIndicatorPin(PIN_IND_BLUE, blue);
    prevBlue = blue;
  }
  if (red != prevRed) {
    writeIndicatorPin(PIN_IND_RED, red);
    prevRed = red;
  }
}

void serviceLink() {
  bool waterNow = computeOnline();
  bool linkNow = computeLinkOnline();

  if (prevOnline && !waterNow) {
    fullConfirmCount = 0;
    stopBuzzerForLinkLoss();
    DBGLN("[B] Sensor water data OFFLINE / invalid");
  } else if (!prevOnline && waterNow) {
    DBGLN("[B] Sensor water data ONLINE");
  }

  if (prevLinkOnline && !linkNow) {
    fillingActive = false;
    fillHaveRef = false;
    fillUpCount = 0;
    // Do not force the pins off here: updateIndicators() still applies any
    // active LED test override from the dashboard.
    logEvent(6, 0);
    DBGLN("[B] ESP-NOW link OFFLINE");
  } else if (!prevLinkOnline && linkNow) {
    logEvent(7, 0);
    DBGLN("[B] ESP-NOW link ONLINE");
  }

  prevOnline = waterNow;
  prevLinkOnline = linkNow;
  updateIndicators(linkNow);
}

// Detect filling from the litre count and drive the BLUE LED:
//   - evaluated once per second.
//   - ON when litres increase for 2-3 samples over a couple of seconds.
//   - A single drastic jump (>40 L in one sample) is a glitch: ignored.
//   - OFF only after litres have NOT increased for 5 s (stable/finished).
void serviceFillDetect() {
  if (!haveValidWater || !computeLinkOnline()) {
    fillingActive = false;
    fillHaveRef = false;
    fillUpCount = 0;
    return;
  }

  uint32_t now = millis();
  if ((uint32_t)(now - fillLastEvalMs) < FILL_LITRE_DEADBAND_MS) return;
  fillLastEvalMs = now;

  uint16_t litres = lastValidLitres;
  if (!fillHaveRef) {
    fillHaveRef = true;
    fillLastLitres = litres;
    fillUpCount = 0;
    fillLastRiseMs = now;
    return;
  }

  int delta = (int)litres - (int)fillLastLitres;
  fillLastLitres = litres;

  if (abs(delta) > (int)FILL_LITRE_MAX_STEP) {
    // One drastic jump is a sensor glitch: ignore it, don't count as filling.
    fillUpCount = 0;
    return;
  }

  if (delta >= (int)FILL_LITRE_STEP_MIN) {
    if (fillUpCount < 255) fillUpCount++;
    fillLastRiseMs = now;
    if (!fillingActive && fillUpCount >= FILL_LITRE_UP_NEEDED) {
      fillingActive = true;
      DBGLN("[B] Filling detected (litres rising) -> BLUE LED");
    }
  } else if (delta <= -(int)FILL_LITRE_STEP_MIN) {
    // Real drop: reset the rising streak.
    fillUpCount = 0;
  }
  // delta == 0 (same litre reading) counts as stable: do not reset upCount,
  // but also do not refresh fillLastRiseMs.

  if (fillingActive && (uint32_t)(now - fillLastRiseMs) >= FILL_LITRE_STABLE_MS) {
    fillingActive = false;
    fillUpCount = 0;
    DBGLN("[B] Filling stopped (litres stable for 5 s)");
  }
}

/* ==========================================================================
   PHYSICAL BUTTON
   ========================================================================== */

void toggleMirrorLightManual() {
  // Single-press manual toggle for the mirror light (Relay 1).
  if (relay1On) {
    mirrorOverride = false;
    autoBlocked = true;
    autoRelay1On = false;
  } else {
    mirrorOverride = true;
    autoBlocked = false;
  }
  applyRelay1();
  DBG("[B] Mirror light manual toggle -> %s\n", relay1On ? "ON" : "OFF");
}

void serviceBuzzerButton() {
  int reading = digitalRead(PIN_BTN_BUZZER_STOP);
  if (reading != buttonLastReading) {
    buttonLastReading = reading;
    buttonLastChangeMs = millis();
  }

  if ((uint32_t)(millis() - buttonLastChangeMs) >= BUTTON_DEBOUNCE_MS &&
      reading != buttonStableState) {
    buttonStableState = reading;
    bool pressed = BUTTON_ACTIVE_LOW ? (reading == LOW) : (reading == HIGH);

    if (pressed) {
      buttonPressActive = true;
      buttonPressStartMs = millis();
    } else if (buttonPressActive) {
      buttonPressActive = false;
      // While the buzzer is beeping/active, the button is a buzzer-stop only.
      // Otherwise it toggles the mirror light.
      bool buzzerBusy = buzzerAlerting || buzzerTesting || warnBeepActive;
      if (buzzerBusy) {
        manualStopBuzzer();
      } else {
        toggleMirrorLightManual();
      }
    }
  }
}

/* ==========================================================================
   OLED
   ========================================================================== */

void initOled() {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000);

  uint8_t address = OLED_I2C_ADDRESS;
  Wire.beginTransmission(address);
  if (Wire.endTransmission() != 0) {
    address = 0x3D;
    Wire.beginTransmission(address);
    if (Wire.endTransmission() != 0) {
      DBGLN("[B] OLED not found - dashboard continues without display");
      return;
    }
    DBGLN("[B] OLED found at 0x3D (config says 0x3C)");
  }

  display.setI2CAddress((uint8_t)(address << 1));
  display.setBusClock(400000);
  display.begin();
  oledReady = true;

  display.setContrast(settings.oledContrast);
  display.sendF("c", settings.oledInvert ? 0x0a7 : 0x0a6);
  display.clearBuffer();
  display.setDrawColor(1);
  display.setFontMode(1);
  display.sendBuffer();
}

// ESP-NOW link symbol: a tick when the link is up, a cross when it is down.
// Drawn from the Open Iconic "check" font so the shape and edges are clean.
// (x, baselineY) is the lower-left corner of the icon.
void drawLinkIcon(int16_t x, int16_t baselineY, bool ok) {
  display.setFont(u8g2_font_open_iconic_check_1x_t);
  display.drawGlyph(x, baselineY, ok ? 0x40 : 0x44);  // 0x40 = tick, 0x44 = cross
}

// Fixed, simple OLED layout:
//   - a small status bar on top: tick/cross left, litres right
//   - the big percentage centred in the space below
void drawOled() {
  if (!oledReady) return;
  if ((uint32_t)(millis() - lastOledMs) < OLED_REFRESH_MS) return;
  lastOledMs = millis();

  bool linkNow = computeLinkOnline();

  static uint8_t appliedContrast = 0;
  static int8_t appliedInvert = -1;
  if (appliedContrast != settings.oledContrast) {
    appliedContrast = settings.oledContrast;
    display.setContrast(appliedContrast);
  }
  if (appliedInvert != (int8_t)settings.oledInvert) {
    appliedInvert = (int8_t)settings.oledInvert;
    display.sendF("c", appliedInvert ? 0x0a7 : 0x0a6);
  }

  display.clearBuffer();
  display.setDrawColor(1);
  display.setFontMode(1);

  // ---- Status bar: link tick/cross (left) + thin smooth litres (right) ----
  drawLinkIcon(1, 9, linkNow);
  display.setFont(u8g2_font_helvR08_tf);
  char litres[12];
  if (haveValidWater) snprintf(litres, sizeof(litres), "%uL", (unsigned)lastValidLitres);
  else                snprintf(litres, sizeof(litres), "--L");
  int16_t lw = (int16_t)display.getStrWidth(litres);
  display.drawStr(OLED_WIDTH - 2 - lw, 9, litres);

  // ---- Big percentage --------------------------------------------------
  char pctNum[8];
  if (haveValidWater) snprintf(pctNum, sizeof(pctNum), "%d", (int)lroundf(lastValidPercent));
  else                snprintf(pctNum, sizeof(pctNum), "--");

  display.setFont(u8g2_font_fub42_tn);
  int16_t asc   = (int16_t)display.getAscent();
  int16_t desc  = (int16_t)display.getDescent();
  int16_t areaH = asc - desc;
  if (areaH < 8) areaH = 8;

  const int16_t gap = 2;

  // Use the real per-glyph advance for the number width: getStrWidth() on the
  // whole string includes side bearings that are not drawn when each glyph is
  // placed individually.
  int16_t numW = 0;
  for (size_t i = 0; pctNum[i]; i++) {
    char ch[2] = {pctNum[i], 0};
    numW += (int16_t)display.getStrWidth(ch);
  }

  // Custom '%' symbol width, shrunk so the whole "NNN%" fits the panel.
  int16_t signW = (areaH * 3) / 4;
  if (signW > 29) signW = 29;
  if (numW + gap + signW > OLED_WIDTH) {
    signW = OLED_WIDTH - numW - gap;
    if (signW < 8) signW = 8;
  }

  // Centre the whole "NNN%" block in the space below the status bar.
  int16_t totalW = numW + gap + signW;
  int16_t x = (OLED_WIDTH - totalW) / 2;
  if (x < 0) x = 0;
  const int16_t regionTop = 13;
  const int16_t regionH = OLED_HEIGHT - regionTop;
  int16_t yTop = regionTop + (regionH - areaH) / 2;
  if (yTop < regionTop) yTop = regionTop;
  int16_t baseline = yTop + asc;

  int16_t numX = x;
  for (size_t i = 0; pctNum[i]; i++) {
    char ch[2] = {pctNum[i], 0};
    display.drawStr(numX, baseline, ch);
    numX += (int16_t)display.getStrWidth(ch);
  }

  // Custom '%' symbol: bold, wide slash + two heavy hollow dots.
  int16_t sx = x + numW + gap;
  int16_t topY = yTop + 2;
  if (topY < 1) topY = 1;
  int16_t bottomY = yTop + areaH - 3;
  if (bottomY > 63) bottomY = 63;
  int16_t r = (areaH >= 40) ? 6 : (areaH >= 36) ? 5 : 4;
  if (r > signW / 2) r = signW / 2;
  if (r < 2) r = 2;
  int16_t x1 = sx + r + 1;
  int16_t y1 = topY + r;
  int16_t x2 = sx + signW - r - 1;
  int16_t y2 = bottomY - r;
  for (int t = -1; t <= 2; t++) {
    display.drawLine(x1 + t, y2, x2 + t, y1);
  }
  int16_t ringMin = r - 2;
  for (int rr = r; rr >= ringMin; rr--) {
    display.drawCircle(x1, y1, rr, U8G2_DRAW_ALL);
    display.drawCircle(x2, y2, rr, U8G2_DRAW_ALL);
  }

  display.sendBuffer();
}

/* ==========================================================================
   JSON API
   ========================================================================== */

String jsonFloatOrNull(bool present, float value, uint8_t decimals) {
  if (!present) return String("null");
  if (!isfinite(value)) return String("null");
  return String((double)value, (unsigned int)decimals);
}

String buildStateJson() {
  bool onlineNow = computeOnline();
  bool linkNow = computeLinkOnline();
  String j;
  j.reserve(1200);

  j += "{";
  j += "\"online\":";        j += onlineNow ? "true" : "false";
  j += ",\"linkOnline\":";   j += linkNow ? "true" : "false";
  j += ",\"stale\":";        j += onlineNow ? "false" : "true";
  j += ",\"sensorValid\":";  j += lastPacketValid ? "true" : "false";
  j += ",\"haveData\":";     j += haveValidWater ? "true" : "false";
  j += ",\"percent\":";      j += jsonFloatOrNull(haveValidWater, lastValidPercent, 2);
  j += ",\"litres\":";
  if (haveValidWater) j += String((unsigned)lastValidLitres);
  else                j += "null";
  j += ",\"distance\":";     j += jsonFloatOrNull(haveValidWater, lastValidDistanceCm, 1);
  j += ",\"filling\":";      j += fillingActive ? "true" : "false";
  j += ",\"linkAgeMs\":";
  if (lastAnyRxMs != 0) j += String((uint32_t)(millis() - lastAnyRxMs));
  else                  j += "-1";

  j += ",\"hcsr04Valid\":";  j += hcValid ? "true" : "false";
  j += ",\"hcsr04Stable\":"; j += hcStableNow ? "true" : "false";
  j += ",\"hcsr04SpreadCm\":"; j += String(hcSpreadCm, 1);
  j += ",\"hcsr04Reversals\":"; j += String((unsigned)hcReversals);
  j += ",\"hcsr04Distance\":"; j += jsonFloatOrNull(haveHcReading, hcDistanceCm, 1);
  j += ",\"hcsr04RawCm\":"; j += jsonFloatOrNull(hcHaveRaw, hcLastRawCm, 1);
  j += ",\"hcsr04EchoUs\":"; j += String(hcLastEchoUs);
  j += ",\"mirrorBackgroundCm\":"; j += jsonFloatOrNull(hcBaselineCm > 0.0f, hcBaselineCm, 1);
  j += ",\"mirrorApproach\":"; j += mirrorApproachNow ? "true" : "false";
  j += ",\"mirrorNear\":";   j += mirrorNearNow ? "true" : "false";
  j += ",\"mirrorWarmup\":"; j += mirrorWarmupNow ? "true" : "false";
  j += ",\"mirrorClosingSteps\":"; j += String((unsigned)hcClosingSteps);
  j += ",\"mirrorNearRun\":"; j += String((unsigned)hcNearRun);
  j += ",\"personDetected\":"; j += personDetected ? "true" : "false";
  j += ",\"relay1\":";       j += relay1On ? "true" : "false";
  j += ",\"mirrorOverride\":"; j += mirrorOverride ? "true" : "false";
  j += ",\"autoBlocked\":";  j += autoBlocked ? "true" : "false";
  j += ",\"mirrorEnabled\":"; j += settings.mirrorEnabled ? "true" : "false";
  j += ",\"relay2\":";       j += relay2On ? "true" : "false";
  j += ",\"indBlueTest\":";  j += indBlueTestOn ? "true" : "false";
  j += ",\"indRedTest\":";   j += indRedTestOn ? "true" : "false";
  j += ",\"redWarn\":";      j += (redWarnBand != 0) ? "true" : "false";
  j += ",\"redWarnBand\":";  j += String((unsigned)redWarnBand);
  j += ",\"redSolid\":";     j += (redWarnBand == 5) ? "true" : "false";
  uint32_t rwOn = 0, rwOff = 0;
  redWarnTiming(redWarnBand, rwOn, rwOff);
  uint32_t rwPeriod = rwOn + rwOff;
  uint32_t rwPhase = (rwPeriod > 0) ? (uint32_t)((millis() - redWarnBandStartMs) % rwPeriod) : 0;
  j += ",\"redWarnOnMs\":";   j += String((unsigned long)rwOn);
  j += ",\"redWarnOffMs\":";  j += String((unsigned long)rwOff);
  j += ",\"redWarnPhaseMs\":"; j += String((unsigned long)rwPhase);
  j += ",\"indBlueOn\":";    j += prevBlue ? "true" : "false";
  j += ",\"indRedOn\":";     j += prevRed  ? "true" : "false";

  j += ",\"buzzerActive\":"; j += (buzzerAlerting || buzzerTesting) ? "true" : "false";
  j += ",\"buzzerTest\":";   j += buzzerTesting ? "true" : "false";
  j += ",\"buzzerTestRemainingMs\":";
  j += buzzerTesting ? String((unsigned long)(BUZZER_TEST_MS - (millis() - buzzerTestStartMs))) : "0";
  j += ",\"buzzerArmed\":";  j += buzzerArmed ? "true" : "false";
  j += ",\"buzzerState\":\""; j += buzzerStateName(); j += "\"";

  j += ",\"motorStart\":";   j += motorStartPressed ? "true" : "false";
  j += ",\"motorStop\":";    j += motorStopPressed ? "true" : "false";
  j += ",\"motorStartRemainingMs\":";
  j += String((unsigned long)motorRemainingMs(true));
  j += ",\"motorStopRemainingMs\":";
  j += String((unsigned long)motorRemainingMs(false));

  j += ",\"aFlags\":";       j += String((unsigned)lastFlags);
  j += ",\"aValidEchoes\":";  j += String((unsigned)lastAValidEchoes);
  j += ",\"aTimeoutEchoes\":"; j += String((unsigned)lastATimeoutEchoes);
  j += ",\"aResetReason\":";  j += String((unsigned)lastAResetReason);
  j += ",\"aUptimeMs\":";     j += String((unsigned long)lastAUptimeMs);
  j += ",\"aProtocol\":";    j += String((unsigned)aProtocolVersion);
  j += ",\"aSettingsRevision\":"; j += String((unsigned long)aSeenRevision);
  j += ",\"settingsRevision\":"; j += String((unsigned long)settings.aRevision);
  j += ",\"settingsSynced\":"; j += (haveASettingsRevision && aSeenRevision == aDesiredRevision) ? "true" : "false";
  j += ",\"capacityL\":";    j += String(settings.tankCapacityL, 0);
  j += ",\"historyIntervalSec\":"; j += String((unsigned)settings.historyIntervalSec);
  j += ",\"historyRetentionDays\":"; j += String((unsigned)settings.historyRetentionDays);
  j += ",\"uptimeMs\":";     j += String((unsigned long)millis());
  j += ",\"apClients\":";    j += String((int)WiFi.softAPgetStationNum());
  j += "}";
  return j;
}

void sendJsonState() {
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.send(200, "application/json", buildStateJson());
}

void sendApiError(int code, const char *message) {
  String j = "{\"error\":\"";
  for (const char *p = message; *p; ++p) {
    char c = *p;
    if (c == '"' || c == '\\') {
      j += '\\';
      j += c;
    } else if (c == '\n') {
      j += "\\n";
    } else if (c == '\r') {
      j += "\\r";
    } else {
      j += c;
    }
  }
  j += "\"}";
  server.sendHeader("Cache-Control", "no-store");
  server.send(code, "application/json", j);
}

/* ==========================================================================
   WEB COMMAND PARSING
   ========================================================================== */

String lowerCopy(String s) {
  s.trim();
  s.toLowerCase();
  return s;
}

bool parseOnValue(const String &raw, bool &out) {
  String b = lowerCopy(raw);
  if (b == "on" || b == "1" || b == "true")  { out = true;  return true; }
  if (b == "off" || b == "0" || b == "false"){ out = false; return true; }

  int key = b.indexOf("\"on\"");
  if (key < 0) return false;
  int colon = b.indexOf(':', key + 4);
  if (colon < 0) return false;

  String v = b.substring(colon + 1);
  v.trim();
  if (v.startsWith("true") || v.startsWith("1"))  { out = true;  return true; }
  if (v.startsWith("false") || v.startsWith("0")) { out = false; return true; }
  return false;
}

bool parseBoolField(const String &raw, const char *name, bool &out) {
  String b = lowerCopy(raw);
  String key = String("\"") + name + "\"";
  int i = b.indexOf(key);
  if (i < 0) return false;
  int colon = b.indexOf(':', i + key.length());
  if (colon < 0) return false;

  String v = b.substring(colon + 1);
  v.trim();
  if (v.startsWith("true") || v.startsWith("1"))  { out = true;  return true; }
  if (v.startsWith("false") || v.startsWith("0")) { out = false; return true; }
  return false;
}

bool parseStringField(const String &raw, const char *name, String &out) {
  String b = lowerCopy(raw);
  String key = String("\"") + name + "\"";
  int i = b.indexOf(key);
  if (i < 0) return false;
  int colon = b.indexOf(':', i + key.length());
  if (colon < 0) return false;
  int q1 = b.indexOf('"', colon + 1);
  if (q1 < 0) return false;
  int q2 = b.indexOf('"', q1 + 1);
  if (q2 < 0) return false;
  out = b.substring(q1 + 1, q2);
  out.trim();
  return out.length() > 0;
}

bool jsonFindValueStart(const String &raw, const char *name, int &start) {
  String key = String("\"") + name + "\"";
  int i = raw.indexOf(key);
  if (i < 0) return false;
  int colon = raw.indexOf(':', i + key.length());
  if (colon < 0) return false;
  start = colon + 1;
  return true;
}

bool jsonFloatField(const String &raw, const char *name, float &out) {
  int start = 0;
  if (!jsonFindValueStart(raw, name, start)) return false;
  char *end = nullptr;
  float v = strtof(raw.c_str() + start, &end);
  if (end == raw.c_str() + start || !isfinite(v)) return false;
  out = v;
  return true;
}

bool jsonIntField(const String &raw, const char *name, long &out) {
  int start = 0;
  if (!jsonFindValueStart(raw, name, start)) return false;
  char *end = nullptr;
  long v = strtol(raw.c_str() + start, &end, 10);
  if (end == raw.c_str() + start) return false;
  out = v;
  return true;
}

bool jsonBoolField(const String &raw, const char *name, bool &out) {
  int start = 0;
  if (!jsonFindValueStart(raw, name, start)) return false;
  while (start < (int)raw.length() && isspace((unsigned char)raw[start])) start++;
  if (raw.startsWith("true", start) || raw.startsWith("1", start)) { out = true; return true; }
  if (raw.startsWith("false", start) || raw.startsWith("0", start)) { out = false; return true; }
  return false;
}

bool jsonStringField(const String &raw, const char *name, String &out) {
  int start = 0;
  if (!jsonFindValueStart(raw, name, start)) return false;
  int q1 = raw.indexOf('"', start);
  if (q1 < 0) return false;
  int q2 = raw.indexOf('"', q1 + 1);
  if (q2 < 0) return false;
  out = raw.substring(q1 + 1, q2);
  out.trim();
  return out.length() > 0;
}

/* ==========================================================================
   HTTP HANDLERS
   ========================================================================== */

void handleRoot() {
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "text/html", DASHBOARD_HTML);
}

void handleState() {
  if (server.method() != HTTP_GET) {
    server.sendHeader("Allow", "GET");
    sendApiError(405, "use GET");
    return;
  }
  sendJsonState();
}

void handleHcPage() {
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "text/html", HC_HTML);
}

// Compact JSON for the live /hc diagnostics page: the current HC-SR04 pipeline
// plus the last HC_LOG_N samples.
void handleHcApi() {
  if (server.method() != HTTP_GET) {
    server.sendHeader("Allow", "GET");
    sendApiError(405, "use GET");
    return;
  }

  String j;
  j.reserve(1600);
  j += "{";
  j += "\"dist\":"; j += jsonFloatOrNull(haveHcReading, hcDistanceCm, 1);
  j += ",\"raw\":"; j += jsonFloatOrNull(hcHaveRaw, hcLastRawCm, 1);
  j += ",\"echoUs\":"; j += String(hcLastEchoUs);
  j += ",\"valid\":"; j += hcValid ? "true" : "false";
  j += ",\"stable\":"; j += hcStableNow ? "true" : "false";
  j += ",\"spread\":"; j += String(hcSpreadCm, 1);
  j += ",\"rev\":"; j += String((unsigned)hcReversals);
  j += ",\"base\":"; j += jsonFloatOrNull(hcBaselineCm > 0.0f, hcBaselineCm, 1);
  j += ",\"appr\":"; j += mirrorApproachNow ? "true" : "false";
  j += ",\"near\":"; j += mirrorNearNow ? "true" : "false";
  j += ",\"warm\":"; j += mirrorWarmupNow ? "true" : "false";
  j += ",\"steps\":"; j += String((unsigned)hcClosingSteps);
  j += ",\"run\":"; j += String((unsigned)hcNearRun);
  j += ",\"person\":"; j += personDetected ? "true" : "false";
  j += ",\"relay1\":"; j += relay1On ? "true" : "false";
  j += ",\"onCm\":"; j += String(settings.mirrorOnCm, 1);
  j += ",\"offCm\":"; j += String(settings.mirrorOffCm, 1);
  j += ",\"dropCm\":"; j += String(HC_NEAR_DROP_CM, 0);
  j += ",\"minSteps\":"; j += String((unsigned)HC_CLOSE_STEPS);
  j += ",\"minRun\":"; j += String((unsigned)HC_NEAR_RUN_SAMPLES);
  j += ",\"confirmMs\":"; j += String((unsigned)HC_MIN_ON_CONFIRM_MS);
  j += ",\"warmupMs\":"; j += String((unsigned long)HC_WARMUP_MS);
  j += ",\"maxRev\":"; j += String((unsigned)HC_MAX_REVERSALS);
  j += ",\"revCm\":"; j += String(HC_REVERSAL_CM, 1);

  uint32_t nowMs = millis();
  j += ",\"log\":[";
  for (uint8_t i = 0; i < hcLogCount; i++) {
    uint8_t idx = (uint8_t)((hcLogHead + HC_LOG_N - hcLogCount + i) % HC_LOG_N);
    HcLogEntry &e = hcLog[idx];
    if (i) j += ",";
    j += "{\"t\":";  j += String((uint32_t)(nowMs - e.ms));
    j += ",\"raw\":"; j += String(e.rawCm, 1);
    j += ",\"d\":";   j += String(e.distCm, 1);
    j += ",\"b\":";   j += String(e.baseCm, 1);
    j += ",\"f\":";   j += String((unsigned)e.flags);
    j += ",\"s\":";   j += String((unsigned)e.steps);
    j += ",\"r\":";   j += String((unsigned)e.run);
    j += "}";
  }
  j += "]}";

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", j);
}

void handleMirrorLight() {
  if (server.method() != HTTP_POST) {
    server.sendHeader("Allow", "POST");
    sendApiError(405, "use POST");
    return;
  }
  String body = server.arg("plain");
  bool on = false;
  if (body.length() > 256 || !parseOnValue(body, on)) {
    sendApiError(400, "invalid body; expected {\"on\":true|false}");
    return;
  }
  setMirrorRequest(on);
  sendJsonState();
}

void handleBulb() {
  if (server.method() != HTTP_POST) {
    server.sendHeader("Allow", "POST");
    sendApiError(405, "use POST");
    return;
  }
  String body = server.arg("plain");
  bool on = false;
  if (body.length() > 256 || !parseOnValue(body, on)) {
    sendApiError(400, "invalid body; expected {\"on\":true|false}");
    return;
  }
  relay2On = on;
  applyRelay2();
  DBG("[B] Bulb relay2 -> %s\n", relay2On ? "ON" : "OFF");
  sendJsonState();
}

void handleBuzzerStop() {
  if (server.method() != HTTP_POST) {
    server.sendHeader("Allow", "POST");
    sendApiError(405, "use POST");
    return;
  }
  if (server.arg("plain").length() > 256) {
    sendApiError(400, "body too large");
    return;
  }
  manualStopBuzzer();
  sendJsonState();
}

void handleBuzzerTest() {
  if (server.method() != HTTP_POST) {
    server.sendHeader("Allow", "POST");
    sendApiError(405, "use POST");
    return;
  }
  if (server.arg("plain").length() > 256) {
    sendApiError(400, "body too large");
    return;
  }
  startBuzzerTest();
  sendJsonState();
}

void handleLedTest() {
  if (server.method() != HTTP_POST) {
    server.sendHeader("Allow", "POST");
    sendApiError(405, "use POST");
    return;
  }
  String body = server.arg("plain");
  String led;
  bool on = false;
  if (body.length() > 256 ||
      !parseStringField(body, "led", led) ||
      !parseBoolField(body, "on", on)) {
    sendApiError(400, "invalid body; expected {\"led\":\"blue|red\",\"on\":true|false}");
    return;
  }
  if (led == "blue") {
    indBlueTestOn = on;
  } else if (led == "red") {
    indRedTestOn = on;
  } else {
    sendApiError(400, "led must be \"blue\" or \"red\"");
    return;
  }
  updateIndicators(computeLinkOnline());
  DBG("[B] LED test %s -> %s\n", led.c_str(), on ? "ON" : "OFF");
  sendJsonState();
}

void handleMotor() {
  if (server.method() != HTTP_POST) {
    server.sendHeader("Allow", "POST");
    sendApiError(405, "use POST");
    return;
  }
  String body = server.arg("plain");
  String button;
  bool pressed = false;
  if (body.length() > 256 ||
      !parseStringField(body, "button", button) ||
      !parseBoolField(body, "pressed", pressed)) {
    sendApiError(400, "invalid body; expected {\"button\":\"start|stop\",\"pressed\":true|false}");
    return;
  }
  if (button != "start" && button != "stop") {
    sendApiError(400, "button must be start or stop");
    return;
  }

  bool startChannel = (button == "start");
  if (pressed) {
    // Manual dashboard press: this is NOT an ESP32 auto-start cycle.
    autoMotorCycleArmed = false;
    autoMotorFillingWait = false;
    autoOffPulsesLeft = 0;
    autoOffPulseHigh = false;
    pressMotor(startChannel);
  } else {
    releaseMotorOutput(startChannel);
  }

  sendJsonState();
}


/* ==========================================================================
   ADMIN API
   ========================================================================== */

String macString(const uint8_t *mac) {
  char buf[18];
  snprintf(buf, sizeof(buf), "%02X:%02X:%02X:%02X:%02X:%02X",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  return String(buf);
}

String buildAdminJson() {
  String j;
  j.reserve(4200);
  uint8_t apMac[6], staMac[6];
  WiFi.softAPmacAddress(apMac);
  WiFi.macAddress(staMac);

  j = "{\"settings\":{";
  j += "\"revision\":"; j += String((unsigned long)settings.revision);
  j += ",\"aRevision\":"; j += String((unsigned long)settings.aRevision);
  j += ",\"fullDistanceCm\":"; j += String(settings.fullDistanceCm, 1);
  j += ",\"emptyDistanceCm\":"; j += String(settings.emptyDistanceCm, 1);
  j += ",\"emptyDeadbandCm\":"; j += String(settings.emptyDeadbandCm, 1);
  j += ",\"tankCapacityL\":"; j += String(settings.tankCapacityL, 0);
  j += ",\"sensorMinCm\":"; j += String(settings.sensorMinCm, 1);
  j += ",\"sensorMaxCm\":"; j += String(settings.sensorMaxCm, 1);
  j += ",\"smoothAlpha\":"; j += String(settings.smoothAlpha, 2);
  j += ",\"jumpLimitCm\":"; j += String(settings.jumpLimitCm, 1);
  j += ",\"stuckTimeoutMs\":"; j += String((unsigned long)settings.stuckTimeoutMs);
  j += ",\"measurePeriodMs\":"; j += String((unsigned)settings.measurePeriodMs);
  j += ",\"sampleSpacingMs\":"; j += String((unsigned)settings.sampleSpacingMs);
  j += ",\"jumpConfirm\":"; j += String((unsigned)settings.jumpConfirm);
  j += ",\"samplesPerCycle\":"; j += String((unsigned)settings.samplesPerCycle);

  j += ",\"mirrorEnabled\":"; j += settings.mirrorEnabled ? "true" : "false";
  j += ",\"mirrorOnCm\":"; j += String(settings.mirrorOnCm, 1);
  j += ",\"mirrorOffCm\":"; j += String(settings.mirrorOffCm, 1);
  j += ",\"mirrorOnConfirmMs\":"; j += String((unsigned)settings.mirrorOnConfirmMs);
  j += ",\"mirrorOffConfirmMs\":"; j += String((unsigned)settings.mirrorOffConfirmMs);
  j += ",\"mirrorInvalidHoldoffMs\":"; j += String((unsigned)settings.mirrorInvalidHoldoffMs);
  j += ",\"mirrorMaxOnMinutes\":"; j += String((unsigned)settings.mirrorMaxOnMinutes);

  j += ",\"buzzerEnabled\":"; j += settings.buzzerEnabled ? "true" : "false";
  j += ",\"buzzerIntensity\":"; j += String((unsigned)settings.buzzerIntensity);
  j += ",\"buzzerConfirmReadings\":"; j += String((unsigned)settings.buzzerConfirmReadings);
  j += ",\"buzzerFullPercent\":"; j += String(settings.buzzerFullPercent, 1);
  j += ",\"buzzerRearmPercent\":"; j += String(settings.buzzerRearmPercent, 1);
  j += ",\"buzzerDurationMs\":"; j += String((unsigned long)settings.buzzerDurationMs);
  j += ",\"buzzerBeepPeriodMs\":"; j += String((unsigned)settings.buzzerBeepPeriodMs);
  j += ",\"buzzerBeepOnMs\":"; j += String((unsigned)settings.buzzerBeepOnMs);

  j += ",\"oledShow\":"; j += String((unsigned)settings.oledShow);
  j += ",\"oledPercentSize\":"; j += String((unsigned)settings.oledPercentSize);
  j += ",\"oledLitresSize\":"; j += String((unsigned)settings.oledLitresSize);
  j += ",\"oledBottomSize\":"; j += String((unsigned)settings.oledBottomSize);
  j += ",\"oledContrast\":"; j += String((unsigned)settings.oledContrast);
  j += ",\"oledInvert\":"; j += settings.oledInvert ? "true" : "false";

  j += ",\"historyIntervalSec\":"; j += String((unsigned)settings.historyIntervalSec);
  j += ",\"historyRetentionDays\":"; j += String((unsigned)settings.historyRetentionDays);
  j += ",\"historyEnabled\":"; j += settings.historyEnabled ? "true" : "false";

  j += ",\"autoOnEnabled\":"; j += settings.autoOnEnabled ? "true" : "false";
  j += ",\"autoOffEnabled\":"; j += settings.autoOffEnabled ? "true" : "false";
  j += ",\"autoOnPercent\":"; j += String(settings.autoOnPercent, 1);
  j += ",\"autoOffPercent\":"; j += String(settings.autoOffPercent, 1);
  j += ",\"autoOnRetryMs\":"; j += String((unsigned long)settings.autoOnRetryMs);
  j += "}";

  j += ",\"info\":{";
  j += "\"bMac\":\"" + macString(apMac) + "\"";
  j += ",\"bStaMac\":\"" + macString(staMac) + "\"";
  j += ",\"aMac\":\"" + macString(ESP32_A_MAC) + "\"";
  j += ",\"ip\":\"" + WiFi.softAPIP().toString() + "\"";
  j += ",\"ssid\":\"" + String(AP_SSID) + "\"";
  j += ",\"channel\":"; j += String(WIFI_CHANNEL);
  j += ",\"bUptimeMs\":"; j += String((unsigned long)millis());
  j += ",\"bResetReason\":"; j += String((unsigned)esp_reset_reason());
  j += ",\"freeHeap\":"; j += String((unsigned long)ESP.getFreeHeap());
  j += ",\"flashSize\":"; j += String((unsigned long)ESP.getFlashChipSize());
  j += ",\"fsTotal\":"; j += String((unsigned long)LittleFS.totalBytes());
  j += ",\"fsUsed\":"; j += String((unsigned long)LittleFS.usedBytes());
  j += ",\"historyLines\":"; j += String((unsigned long)historyLineCount);
  j += ",\"historySeq\":"; j += String((unsigned long)historySeq);
  j += ",\"eventSeq\":"; j += String((unsigned long)eventSeq);
  j += ",\"linkOnline\":"; j += computeLinkOnline() ? "true" : "false";
  j += ",\"waterOnline\":"; j += computeOnline() ? "true" : "false";
  j += ",\"aSettingsRevision\":"; j += String((unsigned long)aSeenRevision);
  j += ",\"settingsSynced\":"; j += (haveASettingsRevision && aSeenRevision == aDesiredRevision) ? "true" : "false";
  j += ",\"aUptimeMs\":"; j += String((unsigned long)lastAUptimeMs);
  j += ",\"aValidEchoes\":"; j += String((unsigned)lastAValidEchoes);
  j += ",\"aTimeoutEchoes\":"; j += String((unsigned)lastATimeoutEchoes);
  j += ",\"aResetReason\":"; j += String((unsigned)lastAResetReason);
  j += ",\"aFlags\":"; j += String((unsigned)lastFlags);
  j += ",\"pins\":{";
  j += "\"trig\":5,\"echo\":18,\"filling\":4,\"draining\":15";   // filling=topmost, draining=overflow
  j += ",\"oledSda\":"; j += String(PIN_I2C_SDA);
  j += ",\"oledScl\":"; j += String(PIN_I2C_SCL);
  j += ",\"hcTrig\":"; j += String(PIN_HCSR_TRIG);
  j += ",\"hcEcho\":"; j += String(PIN_HCSR_ECHO);
  j += ",\"relay1\":"; j += String(PIN_RELAY1);
  j += ",\"relay2\":"; j += String(PIN_RELAY2);
  j += ",\"buzzer\":"; j += String(PIN_BUZZER);
  j += ",\"button\":"; j += String(PIN_BTN_BUZZER_STOP);
  j += ",\"indBlue\":"; j += String(PIN_IND_BLUE);
  j += ",\"indRed\":"; j += String(PIN_IND_RED);
  j += ",\"rfStart\":"; j += String(PIN_RF_START);
  j += ",\"rfStop\":"; j += String(PIN_RF_STOP);
  j += "}}";

  j += ",\"state\":";
  j += buildStateJson();
  j += "}";
  return j;
}

void sendAdminJson() {
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.send(200, "application/json", buildAdminJson());
}

void handleAdminSettings() {
  if (!verifyAdmin()) { sendApiError(401, "admin login required"); return; }
  if (server.method() == HTTP_GET) {
    sendAdminJson();
    return;
  }
  if (server.method() != HTTP_POST) {
    server.sendHeader("Allow", "GET, POST");
    sendApiError(405, "use GET or POST");
    return;
  }
  String body = server.arg("plain");
  if (body.length() > 4096) { sendApiError(413, "body too large"); return; }

  AppSettings old = settings;
  float f = 0.0f;
  long n = 0;
  bool b = false;

  if (jsonFloatField(body, "fullDistanceCm", f)) settings.fullDistanceCm = f;
  if (jsonFloatField(body, "emptyDistanceCm", f)) settings.emptyDistanceCm = f;
  if (jsonFloatField(body, "emptyDeadbandCm", f)) settings.emptyDeadbandCm = f;
  if (jsonFloatField(body, "tankCapacityL", f)) settings.tankCapacityL = f;
  if (jsonFloatField(body, "sensorMinCm", f)) settings.sensorMinCm = f;
  if (jsonFloatField(body, "sensorMaxCm", f)) settings.sensorMaxCm = f;
  if (jsonFloatField(body, "smoothAlpha", f)) settings.smoothAlpha = f;
  if (jsonFloatField(body, "jumpLimitCm", f)) settings.jumpLimitCm = f;
  if (jsonIntField(body, "stuckTimeoutMs", n)) settings.stuckTimeoutMs = (uint32_t)constrain(n, 10000L, 86400000L);
  if (jsonIntField(body, "measurePeriodMs", n)) settings.measurePeriodMs = (uint16_t)constrain(n, 200L, 10000L);
  if (jsonIntField(body, "sampleSpacingMs", n)) settings.sampleSpacingMs = (uint16_t)constrain(n, 20L, 500L);
  if (jsonIntField(body, "jumpConfirm", n)) settings.jumpConfirm = (uint8_t)constrain(n, 1L, 10L);
  if (jsonIntField(body, "samplesPerCycle", n)) settings.samplesPerCycle = (uint8_t)constrain(n, 3L, 9L);

  if (jsonBoolField(body, "mirrorEnabled", b)) settings.mirrorEnabled = b ? 1 : 0;
  if (jsonFloatField(body, "mirrorOnCm", f)) settings.mirrorOnCm = f;
  if (jsonFloatField(body, "mirrorOffCm", f)) settings.mirrorOffCm = f;
  if (jsonIntField(body, "mirrorOnConfirmMs", n)) settings.mirrorOnConfirmMs = (uint16_t)constrain(n, (long)HC_MIN_ON_CONFIRM_MS, 10000L);
  if (jsonIntField(body, "mirrorOffConfirmMs", n)) settings.mirrorOffConfirmMs = (uint16_t)constrain(n, 50L, 10000L);
  if (jsonIntField(body, "mirrorInvalidHoldoffMs", n)) settings.mirrorInvalidHoldoffMs = (uint16_t)constrain(n, 0L, 60000L);
  if (jsonIntField(body, "mirrorMaxOnMinutes", n)) settings.mirrorMaxOnMinutes = (uint16_t)constrain(n, 0L, 1440L);

  if (jsonBoolField(body, "buzzerEnabled", b)) settings.buzzerEnabled = b ? 1 : 0;
  if (jsonIntField(body, "buzzerIntensity", n)) settings.buzzerIntensity = (uint8_t)constrain(n, 0L, 100L);
  if (jsonIntField(body, "buzzerConfirmReadings", n)) settings.buzzerConfirmReadings = (uint8_t)constrain(n, 1L, 20L);
  if (jsonFloatField(body, "buzzerFullPercent", f)) settings.buzzerFullPercent = f;
  if (jsonFloatField(body, "buzzerRearmPercent", f)) settings.buzzerRearmPercent = f;
  if (jsonIntField(body, "buzzerDurationMs", n)) settings.buzzerDurationMs = (uint32_t)constrain(n, 1000L, 600000L);
  if (jsonIntField(body, "buzzerBeepPeriodMs", n)) settings.buzzerBeepPeriodMs = (uint16_t)constrain(n, 100L, 5000L);
  if (jsonIntField(body, "buzzerBeepOnMs", n)) settings.buzzerBeepOnMs = (uint16_t)constrain(n, 10L, 5000L);

  if (jsonIntField(body, "oledShow", n)) settings.oledShow = (uint8_t)(n & 0x3F);
  if (jsonIntField(body, "oledPercentSize", n)) settings.oledPercentSize = (uint8_t)constrain(n, 1L, 6L);
  if (jsonIntField(body, "oledLitresSize", n)) settings.oledLitresSize = (uint8_t)constrain(n, 1L, 6L);
  if (jsonIntField(body, "oledBottomSize", n)) settings.oledBottomSize = (uint8_t)constrain(n, 1L, 4L);
  if (jsonIntField(body, "oledContrast", n)) settings.oledContrast = (uint8_t)constrain(n, 1L, 255L);
  if (jsonBoolField(body, "oledInvert", b)) settings.oledInvert = b ? 1 : 0;

  if (jsonIntField(body, "historyIntervalSec", n)) settings.historyIntervalSec = (uint16_t)constrain(n, (long)HISTORY_MIN_INTERVAL_SEC, (long)HISTORY_MAX_INTERVAL_SEC);
  if (jsonIntField(body, "historyRetentionDays", n)) settings.historyRetentionDays = (uint8_t)constrain(n, 1L, 30L);
  if (jsonBoolField(body, "historyEnabled", b)) settings.historyEnabled = b ? 1 : 0;

  if (jsonBoolField(body, "autoOnEnabled", b)) settings.autoOnEnabled = b ? 1 : 0;
  if (jsonBoolField(body, "autoOffEnabled", b)) settings.autoOffEnabled = b ? 1 : 0;
  if (jsonFloatField(body, "autoOnPercent", f)) settings.autoOnPercent = f;
  if (jsonFloatField(body, "autoOffPercent", f)) settings.autoOffPercent = f;
  if (jsonIntField(body, "autoOnRetryMs", n)) settings.autoOnRetryMs = (uint32_t)constrain(n, 30000L, 900000L);

  clampSettings(settings);
  commitSettings(old);
  // Turning the ultrasonic sensor ON returns Relay 1 to automatic control.
  if (!old.mirrorEnabled && settings.mirrorEnabled) {
    mirrorOverride = false;
    autoBlocked = false;
    autoRelay1On = false;
    autoRelay1OnSinceMs = 0;
    hcWarmupStartMs = millis();
    applyRelay1();
    DBGLN("[B] Ultrasonic sensor enabled -> Relay 1 back to auto");
  }
  if (settings.aRevision != old.aRevision) {
    if (aProtocolVersion >= 2) pushSettingsToA();
    logEvent(11, (float)settings.aRevision);
  }
  sendAdminJson();
}

void handleAdminRebootA() {
  if (!verifyAdmin()) { sendApiError(401, "admin login required"); return; }
  if (server.method() != HTTP_POST) {
    server.sendHeader("Allow", "POST");
    sendApiError(405, "use POST");
    return;
  }
  sendCommandToA(CMD_REBOOT_A, true);
  logEvent(10, 1);
  server.send(200, "application/json", "{\"ok\":true,\"message\":\"reboot sent to ESP32_A\"}");
}

void handleAdminRebootB() {
  if (!verifyAdmin()) { sendApiError(401, "admin login required"); return; }
  if (server.method() != HTTP_POST) {
    server.sendHeader("Allow", "POST");
    sendApiError(405, "use POST");
    return;
  }
  logEvent(10, 2);
  server.sendHeader("Connection", "close");
  server.send(200, "application/json", "{\"ok\":true,\"message\":\"ESP32_B rebooting\"}");
  delay(400);
  ESP.restart();
}

void handleHistory() {
  if (!verifyAdmin()) { sendApiError(401, "admin login required"); return; }
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", buildHistoryJson());
}

void handleEvents() {
  if (!verifyAdmin()) { sendApiError(401, "admin login required"); return; }
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", buildEventsJson());
}

void handleAdminClearData() {
  if (!verifyAdmin()) { sendApiError(401, "admin login required"); return; }
  if (server.method() != HTTP_POST) {
    server.sendHeader("Allow", "POST");
    sendApiError(405, "use POST");
    return;
  }
  String body = server.arg("plain");
  bool clearHistory = false, clearEvents = false;
  jsonBoolField(body, "history", clearHistory);
  jsonBoolField(body, "events", clearEvents);
  if (!clearHistory && !clearEvents) { sendApiError(400, "nothing to clear"); return; }

  if (clearHistory) {
    LittleFS.remove(HISTORY_FILE);
    historySeq = 0;
    historyLineCount = 0;
    historyLastSampleMs = millis();
  }
  if (clearEvents) {
    LittleFS.remove(EVENTS_FILE);
    for (uint8_t i = 0; i < 16; i++) lastEventLogMs[i] = 0;
    eventSeq = 0;
  }
  if (!clearEvents) logEvent(13, clearHistory ? 1 : 0);
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleNotFound() {
  sendApiError(404, "not found");
}

/* ==========================================================================
   ESP-NOW
   ========================================================================== */

// Runs in the Wi-Fi driver task: only copy into the queue.
void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (!rxQueue || !info || !data || len <= 0 || len > 64) return;
  RxItem item;
  memset(&item, 0, sizeof(item));
  item.len = (uint8_t)len;
  memcpy(item.data, data, len);
  memcpy(item.src, info->src_addr, 6);
  xQueueSend(rxQueue, &item, 0);
}

void ensureEspNowPeerB();

void sendStatus() {
  StatusPacket st;
  memset(&st, 0, sizeof(st));
  st.magic = PKT_MAGIC;
  st.version = aProtocolVersion;
  st.type = PKT_STATUS;
  st.seq = ++statusSeq;
  st.uptimeMs = millis();
  st.ackSeq = lastAckSeq;

  if (relay1On)      st.flags |= STATUS_RELAY1;
  if (relay2On)      st.flags |= STATUS_RELAY2;
  if (buzzerAlerting || buzzerTesting) st.flags |= STATUS_BUZZER;
  if (motorStartPressed) st.flags |= STATUS_MOTOR_START;
  if (motorStopPressed)  st.flags |= STATUS_MOTOR_STOP;
  if (personDetected) st.flags |= STATUS_PERSON;
  if (computeOnline()) st.flags |= STATUS_WATER_ONLINE;

  st.hcDistanceCm = haveHcReading ? hcDistanceCm : 0.0f;
  st.waterPercent = haveValidWater ? lastValidPercent : 0.0f;
  st.waterDistanceCm = haveValidWater ? lastValidDistanceCm : 0.0f;
  st.hcValid = hcValid ? 1 : 0;
  st.crc = crc16((const uint8_t *)&st, offsetof(StatusPacket, crc));

  lastStatusTxMs = millis();
  esp_err_t err = esp_now_send(ESP32_A_MAC, (const uint8_t *)&st, sizeof(st));
  if (err != ESP_OK) {
    ensureEspNowPeerB();
  }
}

void handleCommandPacket(const RxItem &item) {
  if (item.len != (int)sizeof(CommandPacket)) return;

  CommandPacket cmd;
  memcpy(&cmd, item.data, sizeof(cmd));
  if (cmd.magic != PKT_MAGIC ||
      (cmd.version != 1 && cmd.version != PROTOCOL_VERSION) ||
      cmd.type != PKT_COMMAND) return;
  if (cmd.crc != crc16((const uint8_t *)&cmd, offsetof(CommandPacket, crc))) return;
  aProtocolVersion = cmd.version;
  lastAnyRxMs = millis();

  bool pressed = (cmd.pressed != 0);
  if (cmd.command == CMD_MOTOR_START) {
    if (pressed) pressMotor(true);
    else         releaseMotorOutput(true);
  } else if (cmd.command == CMD_MOTOR_STOP) {
    if (pressed) pressMotor(false);
    else         releaseMotorOutput(false);
  } else {
    return;
  }

  lastAckSeq = cmd.seq;
  sendStatus();
  DBG("[B] A command=%u pressed=%u seq=%lu\n",
      (unsigned)cmd.command, (unsigned)cmd.pressed,
      (unsigned long)cmd.seq);
}

void handleWaterPacket(const RxItem &item) {
  uint8_t  version = 0;
  uint16_t flags = 0;
  uint32_t seq = 0;
  uint32_t uptimeMs = 0;
  uint32_t settingsRevision = 0;
  float    distanceCm = 0.0f;
  float    percent = 0.0f;
  uint16_t litres = 0;
  uint8_t  valid = 0;
  uint8_t  filling = 0;
  uint8_t  draining = 0;
  uint8_t  validEchoes = 0;
  uint8_t  timeoutEchoes = 0;
  uint8_t  resetReason = 0;

  if (item.len == (int)sizeof(WaterPacket)) {
    WaterPacket pkt;
    memcpy(&pkt, item.data, sizeof(pkt));
    if (pkt.magic != PKT_MAGIC || pkt.version != PROTOCOL_VERSION ||
        pkt.type != PKT_DATA) return;
    if (pkt.crc != crc16((const uint8_t *)&pkt, offsetof(WaterPacket, crc))) return;

    version = pkt.version;
    flags = pkt.flags;
    seq = pkt.seq;
    uptimeMs = pkt.uptimeMs;
    distanceCm = pkt.distanceCm;
    percent = pkt.percent;
    litres = pkt.litres;
    valid = pkt.valid;
    filling = pkt.filling;
    draining = pkt.draining;
    validEchoes = pkt.validEchoes;
    timeoutEchoes = pkt.timeoutEchoes;
    resetReason = pkt.resetReason;
    settingsRevision = pkt.settingsRevision;
  } else if (item.len == (int)sizeof(WaterPacketV1)) {
    WaterPacketV1 pkt;
    memcpy(&pkt, item.data, sizeof(pkt));
    if (pkt.magic != PKT_MAGIC || pkt.version != 1 ||
        pkt.type != PKT_DATA) return;
    if (pkt.crc != crc16((const uint8_t *)&pkt, offsetof(WaterPacketV1, crc))) return;

    version = pkt.version;
    flags = pkt.flags;
    seq = pkt.seq;
    uptimeMs = pkt.uptimeMs;
    distanceCm = pkt.distanceCm;
    percent = pkt.percent;
    litres = pkt.litres;
    valid = pkt.valid;
    filling = pkt.filling;
    draining = pkt.draining;
  } else {
    return;
  }

  uint32_t now = millis();
  aProtocolVersion = version;
  // Any valid packet from A proves ESP-NOW link is alive.
  lastAnyRxMs = now;

  // Duplicate / out-of-order / restart handling.
  bool accept = true;
  if (haveSeq) {
    int32_t diff = (int32_t)(seq - lastSeq);
    bool restarted = (uptimeMs + 1000UL < lastAUptimeMs);
    if (diff == 0) accept = false;
    else if (diff < 0 && !restarted) accept = false;
  }
  if (!accept) return;

  uint16_t oldFlags = lastFlags;
  lastSeq = seq;
  lastAUptimeMs = uptimeMs;
  haveSeq = true;
  lastFlags = flags;
  // The A-side level probes (filling/draining flags) are no longer used. The
  // BLUE LED is driven by serviceFillDetect(); the RED LED follows the buzzer
  // beeps and the low-water warning pattern.

  if (version >= 2) {
    lastAValidEchoes = validEchoes;
    lastATimeoutEchoes = timeoutEchoes;
    lastAResetReason = resetReason;
    aSeenRevision = settingsRevision;
    haveASettingsRevision = true;
    if (aSeenRevision != aDesiredRevision) lastSettingsPushMs = 0;
  } else {
    lastAValidEchoes = 0;
    lastATimeoutEchoes = 0;
    lastAResetReason = 0;
    haveASettingsRevision = false;
  }

  uint16_t raised = flags & (uint16_t)~oldFlags;
  if (raised & FLAG_NO_ECHO) logEvent(1, distanceCm);
  if (raised & FLAG_TIMEOUT) logEvent(2, (float)timeoutEchoes);
  if (raised & FLAG_JUMP) logEvent(3, distanceCm);
  if (raised & FLAG_STUCK) logEvent(4, distanceCm);
  if (raised & FLAG_RANGE) logEvent(5, distanceCm);

  float p = percent;
  float d = distanceCm;
  lastPacketValid = (valid != 0) && isfinite(p) && isfinite(d);
  if (!lastPacketValid) fullConfirmCount = 0;

  if (lastPacketValid) {
    if (p < 0.0f) p = 0.0f;
    if (p > 100.0f) p = 100.0f;
    if (d < 0.0f) d = 0.0f;

    lastValidPercent = p;
    lastValidDistanceCm = d;
    lastValidLitres = litres;
    long capLitres = lroundf(settings.tankCapacityL);
    if (lastValidLitres > capLitres) lastValidLitres = (uint16_t)capLitres;
    lastValidRxMs = now;
    haveValidWater = true;

#if DEBUG_SERIAL
    // Cross-check the percentage A computed against the shared calibration.
    // A mismatch means A is still running an old/reversed calibration; the
    // log makes that visible instead of silently showing wrong levels.
    if (version >= 2 && haveASettingsRevision && aSeenRevision == aDesiredRevision) {
      float span = settings.emptyDistanceCm - settings.fullDistanceCm;
      if (span >= 1.0f) {
        float expect = (settings.emptyDistanceCm - d) * 100.0f / span;
        expect = constrain(expect, 0.0f, 100.0f);
        static uint32_t lastMismatchLogMs = 0;
        if (fabsf(expect - p) > 2.0f &&
            (uint32_t)(millis() - lastMismatchLogMs) > 10000UL) {
          lastMismatchLogMs = millis();
          DBG("[B] WARN percent/distance disagree: d=%.1f p=%.1f expected=%.1f\n",
              d, p, expect);
        }
      }
    }
#endif

    updateBuzzerFromWater(p, true);
  }

  lastAckSeq = seq;
  sendStatus();

  DBG("[B] RX v%u seq=%lu valid=%u d=%.1fcm p=%.1f%% L=%u fill=%u drain=%u flags=0x%04X\n",
      (unsigned)version, (unsigned long)seq, (unsigned)valid,
      distanceCm, percent, (unsigned)litres,
      (unsigned)filling, (unsigned)draining, (unsigned)flags);
}

void serviceEspNowQueue() {
  if (!rxQueue) return;
  RxItem item;
  while (xQueueReceive(rxQueue, &item, 0) == pdTRUE) {
    if (item.len >= 6 && item.data[5] == PKT_COMMAND) {
      handleCommandPacket(item);
    } else {
      handleWaterPacket(item);
    }
  }
}

void setupEspNow() {
  if (esp_now_init() != ESP_OK) {
    DBGLN("[B] ESP-NOW init FAILED");
    return;
  }
  esp_now_register_recv_cb(onDataRecv);

  esp_now_peer_info_t peer;
  memset(&peer, 0, sizeof(peer));
  memcpy(peer.peer_addr, ESP32_A_MAC, 6);
  peer.channel = WIFI_CHANNEL;
  peer.encrypt = false;
  peer.ifidx = WIFI_IF_AP;

  esp_err_t err = esp_now_add_peer(&peer);
  if (err != ESP_OK && err != ESP_ERR_ESPNOW_EXIST) {
    DBG("[B] esp_now_add_peer failed: %d\n", (int)err);
  }
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  DBG("[B] ESP-NOW ready on channel %d\n", WIFI_CHANNEL);
}

void ensureEspNowPeerB() {
  esp_now_peer_info_t peer;
  memset(&peer, 0, sizeof(peer));
  memcpy(peer.peer_addr, ESP32_A_MAC, 6);
  peer.channel = WIFI_CHANNEL;
  peer.encrypt = false;
  peer.ifidx = WIFI_IF_AP;
  if (!esp_now_is_peer_exist(ESP32_A_MAC)) {
    esp_err_t err = esp_now_add_peer(&peer);
    if (err != ESP_OK && err != ESP_ERR_ESPNOW_EXIST) {
      DBG("[B] esp_now_add_peer retry failed: %d\n", (int)err);
    }
  }
}

void ensureEspNowB() {
  // Keep AP/ESP-NOW channel, power and peer stable for continuous A<->B link.
  esp_wifi_set_ps(WIFI_PS_NONE);
  esp_wifi_set_max_tx_power(78);
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  ensureEspNowPeerB();
}

void serviceStatusTx() {
  static uint32_t lastPeerCheckMs = 0;
  uint32_t now = millis();
  if ((uint32_t)(now - lastPeerCheckMs) >= 3000UL) {
    lastPeerCheckMs = now;
    ensureEspNowB();
  }
  if ((uint32_t)(now - lastStatusTxMs) >= STATUS_TX_PERIOD_MS) {
    sendStatus();
  }
}

/* ==========================================================================
   SETUP
   ========================================================================== */

void setup() {
  initSafeOutputs();

  Serial.begin(115200);
  delay(250);
  Serial.println();
  Serial.println("==============================================");
  Serial.println(" Smart Water Tank - ESP32_B main controller");
  Serial.println("==============================================");

  loadSettings();

  // Relay 1 (Mirror Light) boots ON. While the ultrasonic sensor is disabled
  // (the default) this is the manual "locked ON" state, and the 3 s button
  // press toggles it ON/OFF. When the sensor is enabled the relay follows the
  // automatic person detection instead.
  if (!settings.mirrorEnabled) {
    mirrorOverride = true;
    autoRelay1On = false;
    applyRelay1();
  }

  if (!LittleFS.begin(true)) {
    Serial.println("[B] LittleFS mount FAILED - history disabled");
  } else {
    loadHistoryMeta();
  }

  // 1) HC-SR04 pins safe.
  digitalWrite(PIN_HCSR_TRIG, LOW);
  pinMode(PIN_HCSR_TRIG, OUTPUT);
  pinMode(PIN_HCSR_ECHO, INPUT);   // Echo MUST be divided to <= 3.3 V
  attachInterrupt(digitalPinToInterrupt(PIN_HCSR_ECHO), hcEchoISR, CHANGE);

  // 2) OLED.
  initOled();

  // 3) Wi-Fi access point with fixed channel (shared with ESP-NOW).
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  esp_wifi_set_ps(WIFI_PS_NONE);
  esp_wifi_set_max_tx_power(78); // ~19.5 dBm max TX power for range (regulatory limits apply)
  IPAddress apIP(192, 168, 4, 1);
  IPAddress gateway(192, 168, 4, 1);
  IPAddress subnet(255, 255, 255, 0);
  if (!WiFi.softAPConfig(apIP, gateway, subnet)) {
    DBGLN("[B] softAPConfig FAILED");
  }
  if (!WiFi.softAP(AP_SSID, AP_WIFI_PASSWORD, WIFI_CHANNEL, false, AP_MAX_CLIENTS)) {
    DBGLN("[B] softAP start FAILED (check password length >= 8)");
  }
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);

  // 4) ESP-NOW queue + radio.
  rxQueue = xQueueCreate(8, sizeof(RxItem));
  if (!rxQueue) DBGLN("[B] Could not create ESP-NOW queue");
  setupEspNow();
  lastStatusTxMs = millis();

  // 5) Web server.
  server.on("/", HTTP_GET, handleRoot);
  server.on("/index.html", HTTP_GET, handleRoot);
  server.on("/hc", HTTP_GET, handleHcPage);
  server.on("/api/state", HTTP_ANY, handleState);
  server.on("/api/hc", HTTP_ANY, handleHcApi);
  server.on("/api/mirror-light", HTTP_ANY, handleMirrorLight);
  server.on("/api/bulb", HTTP_ANY, handleBulb);
  server.on("/api/buzzer/stop", HTTP_ANY, handleBuzzerStop);
  server.on("/api/buzzer/test", HTTP_ANY, handleBuzzerTest);
  server.on("/api/led/test", HTTP_ANY, handleLedTest);
  server.on("/api/motor", HTTP_ANY, handleMotor);
  server.on("/api/admin/settings", HTTP_ANY, handleAdminSettings);
  server.on("/api/admin/reboot-a", HTTP_ANY, handleAdminRebootA);
  server.on("/api/admin/reboot-b", HTTP_ANY, handleAdminRebootB);
  server.on("/api/admin/clear-data", HTTP_ANY, handleAdminClearData);
  server.on("/api/history", HTTP_ANY, handleHistory);
  server.on("/api/events", HTTP_ANY, handleEvents);
  server.onNotFound(handleNotFound);
  server.begin();

  // 5b) ArduinoOTA - wireless firmware uploads over ESP32_B AP (192.168.4.1).
  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword(OTA_PASSWORD);
  ArduinoOTA.onStart([]() {
    String type = (ArduinoOTA.getCommand() == U_FLASH) ? "sketch" : "filesystem";
    Serial.printf("[B] OTA start: %s\n", type.c_str());
  });
  ArduinoOTA.onEnd([]() {
    Serial.println("\n[B] OTA end");
  });
  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
    if (total) Serial.printf("[B] OTA progress: %u%%\r", (progress * 100U) / total);
  });
  ArduinoOTA.onError([](ota_error_t error) {
    Serial.printf("\n[B] OTA error[%u]: ", error);
    if (error == OTA_AUTH_ERROR) Serial.println("Auth Failed");
    else if (error == OTA_BEGIN_ERROR) Serial.println("Begin Failed");
    else if (error == OTA_CONNECT_ERROR) Serial.println("Connect Failed");
    else if (error == OTA_RECEIVE_ERROR) Serial.println("Receive Failed");
    else if (error == OTA_END_ERROR) Serial.println("End Failed");
    else Serial.println("Unknown");
  });
  ArduinoOTA.begin();
  Serial.printf("OTA hostname: %s\n", OTA_HOSTNAME);
  Serial.println("OTA: ready (connect laptop to ESP32_B AP for wireless upload)");

  // 6) Timers.
  hcNextSampleMs = millis() + 300;
  hcWarmupStartMs = millis();      // allow the HC-SR04 background to settle first
  lastOledMs = 0;
  historyLastSampleMs = millis();
  lastSettingsPushMs = 0;

  // 7) Diagnostics (always print MACs - needed for configuration).
  uint8_t apMac[6], staMac[6];
  WiFi.softAPmacAddress(apMac);
  WiFi.macAddress(staMac);
  Serial.printf("AP SSID: %s\n", AP_SSID);
  Serial.printf("AP password: %s  (change before deployment)\n", AP_WIFI_PASSWORD);
  Serial.printf("Dashboard: http://%s/\n", WiFi.softAPIP().toString().c_str());
  Serial.printf("Channel: %d (ESP-NOW + AP; must match ESP32_A)\n", WIFI_CHANNEL);
  Serial.printf("ESP32_B AP MAC  (use in ESP32_A): %02X:%02X:%02X:%02X:%02X:%02X\n",
                apMac[0], apMac[1], apMac[2], apMac[3], apMac[4], apMac[5]);
  Serial.printf("ESP32_B STA MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
                staMac[0], staMac[1], staMac[2], staMac[3], staMac[4], staMac[5]);
  Serial.printf("Target ESP32_A MAC (must be A STA MAC): %02X:%02X:%02X:%02X:%02X:%02X\n",
                ESP32_A_MAC[0], ESP32_A_MAC[1], ESP32_A_MAC[2],
                ESP32_A_MAC[3], ESP32_A_MAC[4], ESP32_A_MAC[5]);
  Serial.printf("Relay active level: %s\n", RELAY_ACTIVE_HIGH ? "HIGH" : "LOW");
  Serial.printf("Motor max press: %lu ms\n", (unsigned long)MOTOR_MAX_PRESS_MS);
  Serial.printf("Buzzer: alert %.1f%%, max %lu s, re-arm below %.1f%%, intensity %u%%\n",
                settings.buzzerFullPercent,
                (unsigned long)(settings.buzzerDurationMs / 1000UL),
                settings.buzzerRearmPercent,
                (unsigned)settings.buzzerIntensity);
  Serial.printf("Mirror: %s, on < %.1f cm, off > %.1f cm, holdoff %u ms\n",
                settings.mirrorEnabled ? "enabled" : "disabled",
                settings.mirrorOnCm, settings.mirrorOffCm,
                (unsigned)settings.mirrorInvalidHoldoffMs);
  Serial.printf("Person gate: IMMEDIATE - first smooth reading within %.0f cm that is "
                ">= %.0f cm closer than background lights the mirror; off %lu ms after "
                "the person leaves. Smooth = <= %u direction reversals (>= %.0f cm). "
                "Warm-up %lu ms\n",
                settings.mirrorOnCm, HC_NEAR_DROP_CM,
                (unsigned long)HC_OFF_DELAY_MS,
                (unsigned)HC_MAX_REVERSALS, HC_REVERSAL_CM,
                (unsigned long)HC_WARMUP_MS);
  Serial.println("HC diagnostics: one 'HC raw=... dist=... stable=... rev=... spread=...' "
                 "line every 2 samples (see below)");
  Serial.printf("History: %s, every %u s, retain %u days (%lu lines)\n",
                settings.historyEnabled ? "enabled" : "disabled",
                (unsigned)settings.historyIntervalSec,
                (unsigned)settings.historyRetentionDays,
                (unsigned long)historyLineCount);
  Serial.printf("Button GPIO %d: short=stop buzzer, hold %lu ms=mirror override\n",
                PIN_BTN_BUZZER_STOP,
                (unsigned long)(BUTTON_LONG_PRESS_MS / 1000));
  Serial.println("Reserved buttons: GPIO 2, 14, 23 (intentionally unassigned)");
  Serial.println("Safe state at boot: relays OFF, RF released, indicators/buzzer OFF");
#if DEBUG_SERIAL
  Serial.println("Diagnostics: ENABLED");
#else
  Serial.println("Diagnostics: disabled");
#endif
  Serial.println("Ready.");
}

/* ==========================================================================
   LOOP (non-blocking)
   ========================================================================== */

void loop() {
  ArduinoOTA.handle();
  serviceEspNowQueue();
  serviceLink();
  serviceFillDetect();
  serviceHcSensor();
  updateAutoRelay1();
  serviceAutoMotor();
  serviceMotorSafety();
  serviceStatusTx();
  serviceBuzzer();
  serviceBuzzerButton();
  serviceSettingsSync();
  serviceHistory();
  drawOled();
  server.handleClient();
  delay(1);
}
