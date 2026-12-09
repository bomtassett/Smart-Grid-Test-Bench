/*
 * SGTB | Module 2 | Switchyard controller firmware
 * Rev 2.1 · December 9, 2026
 * Owner: Mathew Larsen · Citadel Grid Solutions · ELEC 421-81
 *
 * Board: ESP32-DevKitC-32E (ESP32-WROOM-32E), Arduino framework
 * Build: PlatformIO, env esp32dev (src/main.cpp), or Arduino IDE (.ino).
 *        Same code in both, on the 2.x and 3.x Arduino-ESP32 cores.
 * Sheets: M2 - Single Branch Breadboard Layout Rev 7, pages 3 and 4
 *         M2 - Single Branch Test Wiring Rev 2 (its relay pages still show the TX2-5V)
 * This build: switchyard A, single-branch test. No signal runs between this
 *         board and the fault-injection board (CST-M2-06).
 *
 * Rev 2.0: S1 and S2 are normally open. They close at start-up, and they open
 *   whenever this board stops driving them: reset, unplugged, a hang that the
 *   watchdog catches, or the 5 V coil supply lost.
 * Rev 2.1: a button held through a reset no longer counts as a press.
 *
 * Protection
 *   Every 520 us the controller reads CT1 (I_SEND), CT2 (I_RECV) and the VT
 *   (V_RECV), passes each through a median of its last three readings (one
 *   bad ADC reading cannot trip anything; it costs one sample of delay) and
 *   keeps a one-cycle RMS (32 samples) of each, and of I_DIFF =
 *   i_send - i_recv taken sample by sample.
 *     87 differential    I_DIFF > 0.20 A                fault in the line section
 *     50 overcurrent     I_SEND > 0.65 A                fault past CT2
 *                        blocked from the S2 close command until 100 ms after
 *                        S2 reads closed (cold transformer inrush)
 *     27 open conductor  V_RECV < 12.0 V and I_SEND < 0.042 A, both one-cycle
 *                        RMS values                     series break
 *   A trip turns K1 and K2 off (S1 and S2 open) and raises TRIP in the same
 *   sample; both status contacts must then read open within 200 ms. Each
 *   protection trip is a pickup; 3 pickups in 60 s lock the zone out (86).
 *
 * Start-up
 *   The board boots with every coil off, so S1 and S2 are open. Nothing
 *   switches for the first second, while the BIAS rail settles. Then S1
 *   closes (S2 stays open) with 87 and 50 running, and the zone waits as long
 *   as it takes for V_RECV to hold 20 V for 100 ms: 24 VAC may come on before
 *   or after this board. Then S2 closes, 50 is blocked until 100 ms after S2
 *   reads closed, and the zone is armed (NORMAL). A trip during start-up
 *   counts a pickup and leaves S1 and S2 open until branch reset.
 *   The 5 V coil supply has to be on by then: if S1 does not read closed
 *   within 200 ms, the start-up stops in FAIL. Press EN once it is on.
 *   Only a power-up or the EN button runs the start-up. After any other reset
 *   (watchdog, crash, brownout) the board starts in FAIL with S1 and S2 open:
 *   BR_RESET (r) clears FAIL, and a second press runs a branch reset.
 *
 * Watchdog
 *   The control task feeds the ESP32 task watchdog every sample. If it stops
 *   for 200 ms (1 s on the 2.x core, whose IDF counts whole seconds), the
 *   watchdog interrupt turns every coil off and the chip resets: the drive
 *   pins go back to inputs, R2 holds each Q1 off, and S1 and S2 stay open.
 *   A board whose watchdog did not start stays in FAIL with S1 and S2 open.
 *
 * Branch reset (BR_RESET button, or r)
 *   Closes S1 only (S2 stays open) and reads one cycle. 87 or 50 picking up,
 *   or V_RECV under 12 V at the end of the cycle, opens S1 again and counts a
 *   pickup. Otherwise S2 closes and the zone is NORMAL again.
 *   Refused in lockout: press RESET_86 (or l) first. RESET_86 clears the
 *   pickups and leaves S1 and S2 open.
 *
 * Switches
 *   S1 = K1, S2 = K2: Omron G5V-2-DC5 with pole 1 COM-NO in the line, so a
 *   switch is closed only while its coil is on. Pole 2 COM-NO reports it: the
 *   GPIO reads LOW while the switch is closed (its S LED lit) and HIGH once it
 *   opens. The ties are wired the same way: for every switch, coil on means
 *   closed. A switch that disagrees with its command for 200 ms raises FAIL.
 *   Ties K5 (T_AB) and K6 (T_AD) are not fitted: their coils are held off and
 *   their status pins, pulled up, read open.
 *
 * Not in this build
 *   CAN restoration (no CAN Pal: GPIO21, 22 open) and the status link to
 *   Module 4 (GPIO15, 5 open). After a line-section trip the load stays dark
 *   until branch reset; the log says where restoration would have started.
 *
 * Zone LEDs
 *   NORMAL  on: armed, S1 and S2 closed. Slow blink: starting up (BIAS rail,
 *           waiting for 24 VAC, or switching by hand). Fast blink: closing
 *           S2, or a branch reset under way.
 *   TRIP    on from a trip until S1 and S2 are closed again, and in FAIL.
 *           TRIP out (GPIO2, Analog Discovery DIO4) follows it.
 *   86      on: locked out.
 *   FAIL    on: a switch has disagreed with its command for 200 ms, a
 *           switching step did not complete, or the board restarted after a
 *           watchdog reset, a crash or a brownout.
 *
 * USB serial, 115200 baud. t_ms is ms since power-up.
 *   ?  status              m  meter line every 500 ms, on or off
 *   t  trip (NORMAL only)  r  branch reset          l  lockout reset
 *   d  print the last fault record: 64 samples before the trip, 64 after
 *   1, 2  open or close S1, S2 by hand (coil checks), from 1 s after reset
 *         until the zone arms. This holds the start-up: 87 runs while either
 *         switch is closed, and r opens both and runs the start-up again.
 *
 * Behaviour to expect
 *   Switching 24 VAC off while armed trips on 27 and counts a pickup: with the
 *   only VT at the receiving end, a lost source looks like an open conductor.
 *   BR_RESET closes the zone again once 24 VAC is back.
 *   Losing the 5 V coil supply while armed opens S1 and S2 by themselves; 27
 *   then trips on the dead line, and the isolation report says they opened
 *   before the decision.
 *   A fault past CT2 that is still there when S2 closes (start-up or branch
 *   reset) is cleared by 50 once its inrush block ends, about 100 ms later.
 */

#include <Arduino.h>
#include <math.h>
#include <stdarg.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_timer.h"
#include "esp_task_wdt.h"
#include "esp_idf_version.h"
#include "esp_system.h"
#include "soc/soc.h"
#include "soc/gpio_reg.h"

// ======================================================================
// Settings
// ======================================================================

const char ZONE = 'A';

// Protection elements. Starting values: the differential setting (CAP-M2-18)
// waits on the standing I_DIFF measured on the built branch (meter, key m).
const float    DIFF_PICKUP_A   = 0.20f;  // 87
const float    OC_PICKUP_A     = 0.65f;  // 50
const float    OPEN_V_MAX      = 12.0f;  // 27: 50 % of 24 V ...
const float    OPEN_I_MAX_A    = 0.042f; //     ... with under 10 % of 0.42 A
const uint32_t INRUSH_BLOCK_MS = 100;    // 50 blocked this long after S2 reads closed

// 86 lockout
const uint8_t  LOCKOUT_PICKUPS   = 3;
const uint32_t LOCKOUT_WINDOW_MS = 60000;

// Every switching step must show on its status contact within this (CAP-M2-06)
const uint32_t SWITCH_CONFIRM_MS = 200;

// Start-up
const uint32_t SETTLE_MS      = 1000;  // BIAS rail: 6 kohm and 47 uF, 0.28 s time constant
const float    SOURCE_V_MIN   = 20.0f; // S2 closes once V_RECV holds this ...
const uint32_t SOURCE_HOLD_MS = 100;   // ... for this long, with S1 closed
const uint32_t RESTART_MS     = 200;   // after switching by hand: K1 and K2 drop out before S1 closes again

// Watchdog: a control task that stops feeding it for this long resets the board
const uint32_t WDT_TIMEOUT_MS = 200;   // the 2.x core rounds it up to whole seconds: 1 s

// Sensing front end (layout page 4, panel c)
const float CT_MV_PER_A = 270.0f;           // 1000:1 into 270 ohm
const float VT_MV_PER_V = 270.0f / 12.0f;   // 12 kohm into a 1:1 ZMPT101B, 270 ohm: 22.5 mV per V
// Trims, 1.00 = nominal. A reading 2 % low against a meter takes 1.02.
const float CT1_TRIM = 1.00f;
const float CT2_TRIM = 1.00f;
const float VT_TRIM  = 1.00f;

// Sampling: one sample every 520 us is 1923 per second, so 32 samples
// are one 60 Hz cycle (16.64 ms against 16.67 ms).
const uint32_t SAMPLE_PERIOD_US = 520;
const uint8_t  N = 32;

// ADC reads averaged per channel per sample. Raise it to 2 if the meter's
// I_diff peak on a healthy line comes near the 87 setting; check that
// "step max" in the status stays well under 520 us.
const uint8_t  ADC_READS = 1;

const uint8_t  CONTACT_SETTLE = 6;    // samples, 3.1 ms: a status reading must hold this long
const uint8_t  BUTTON_SETTLE  = 58;   // samples, 30 ms
const uint32_t METER_PERIOD_MS = 500;
const uint32_t SERIAL_BAUD = 115200;

// ======================================================================
// Pins (layout Rev 7, page 3; same pins at switchyards B to D)
// ======================================================================

const uint8_t PIN_DRV_S1   = 16;   // K1 coil: HIGH = coil on = S1 closed
const uint8_t PIN_DRV_S2   = 17;   // K2 coil
const uint8_t PIN_STAT_S1  = 25;   // K1 pole 2 NO: LOW = S1 closed
const uint8_t PIN_STAT_S2  = 26;   // K2 pole 2 NO
const uint8_t PIN_DRV_TAB  = 18;   // K5 coil, tie to B (not fitted): held off
const uint8_t PIN_DRV_TAD  = 19;   // K6 coil, tie to D (not fitted): held off
const uint8_t PIN_STAT_TAB = 27;   // K5 pole 2 NO: LOW = tie closed
const uint8_t PIN_STAT_TAD = 14;   // K6 pole 2 NO
const uint8_t PIN_I_SEND   = 36;   // CT1, ADC1
const uint8_t PIN_I_RECV   = 39;   // CT2, ADC1
const uint8_t PIN_V_RECV   = 34;   // VT, ADC1
const uint8_t PIN_LED_NORMAL = 32;
const uint8_t PIN_LED_TRIP   = 33;
const uint8_t PIN_LED_86     = 23;
const uint8_t PIN_LED_FAIL   = 13;
const uint8_t PIN_TRIP_OUT   = 2;  // HIGH = tripped. A strapping pin: it idles low.
const uint8_t PIN_BR_RESET   = 4;  // button to ground, internal pull-up
const uint8_t PIN_RESET_86   = 35; // button to ground, 10 kohm pull-up on the board
// Serial2 is never started: its default pins are 16 and 17, the K1 and K2 drives.
// 21, 22 (CAN Pal) and 15, 5 (Module 4 link) are left alone.

// Every coil drive, for the watchdog interrupt (all four are GPIO0 to 31)
constexpr uint32_t COIL_PINS_MASK = (1UL << PIN_DRV_S1) | (1UL << PIN_DRV_S2) |
                                    (1UL << PIN_DRV_TAB) | (1UL << PIN_DRV_TAD);

// ======================================================================
// Types and state
// ======================================================================

enum Element : uint8_t { EL_NONE, EL_87, EL_50, EL_27, EL_MANUAL };
enum State : uint8_t {
  ST_STARTING,   // S1 and S2 open while the BIAS rail settles, or switched by hand (1, 2)
  ST_SOURCE,     // start-up: S1 closed, S2 open, waiting for 24 VAC at V_RECV
  ST_NORMAL,     // armed, S1 and S2 closed
  ST_ISOLATING,  // tripped: waiting for both status contacts to read open
  ST_TRIPPED,    // S1 and S2 open, waiting for branch reset
  ST_LOCKOUT,    // 86: branch reset refused until lockout reset
  ST_TEST,       // branch reset: S1 closed, S2 open, reading one cycle
  ST_CLOSING,    // closing S2 (start-up or branch reset), 50 blocked
  ST_FAILED      // a switch did not follow its command, or an unexpected restart: stopped
};

struct Input {          // a debounced contact or button; true = pin reads LOW
  uint8_t  pin;
  uint8_t  settle;      // samples a new reading has to hold
  bool     raw;
  bool     state;       // debounced state
  uint8_t  count;
  uint8_t  stable;      // samples since the reading last changed, up to 255
  uint32_t rawSinceUs;  // when the reading last changed
};

struct Switch {
  const char *name;
  uint8_t  drvPin;
  Input    status;      // true = contact closed
  bool     cmdClosed;   // = coil on
  bool     mismatch;
  uint32_t mismatchSinceMs;
  bool     alarm;
};

struct Meas {
  float iSend, iRecv, iDiff, vRecv;     // one-cycle RMS of the AC part
};

struct Sample { float iSend, iRecv, vRecv; };
struct Msg { char text[136]; };

static Switch sw[4];   // S1, S2, T_AB, T_AD
static Input  btnBr, btn86;
static Meas   m;

static float   bufSend[N], bufRecv[N], bufV[N];
static uint8_t bufIdx = 0, bufFill = 0;
static Sample  latest;                // this sample as read, bias still in it
static Sample  prev1, prev2;          // the two readings before it
static Sample  bias;                  // slow average of each channel: its DC bias
static bool    biasSet = false;

static State    state = ST_STARTING;
static uint32_t stateSinceMs = 0;
static bool     byHand = false;          // ST_STARTING: 1 and 2 switch S1 and S2, start-up held
static uint32_t startAtMs = SETTLE_MS;   // ST_STARTING: S1 closes at this time
static bool     s1Confirmed = false;     // ST_SOURCE: S1 has read closed
static bool     srcTiming = false;       // ST_SOURCE: V_RECV has held SOURCE_V_MIN ...
static uint32_t srcSinceMs = 0;          // ... since this time
static bool     closingFromStart = false;
static uint32_t ocBlockUntilMs = 0;
static uint16_t testSamples = 0;
static uint32_t pickupAt[LOCKOUT_PICKUPS];
static uint8_t  pickups = 0;
static bool     wdtOk = false;           // task watchdog running, control task on it
static uint32_t wdtMs = 0;               // its timeout as set
static esp_reset_reason_t resetWhy = ESP_RST_UNKNOWN;

// the trip being handled
static Element  tripEl = EL_NONE;
static State    tripFrom = ST_NORMAL;    // the state the trip came from
static bool     tripCounts = false;
static bool     tripCmdClosed[2];        // S1, S2 commanded closed until the trip
static bool     tripReadOpen[2];         // S1, S2 read open (debounced) at the decision
static bool     tripDropped[2];          // opened before the decision while commanded closed
static uint32_t tripUs = 0, tripMs = 0;

// fault record: REC_PRE samples before the decision, REC_POST from it on, as
// read (before the median). A dump takes out the bias held at the trip.
const uint8_t REC_PRE = 64, REC_POST = 64;
static Sample   hist[REC_PRE];
static uint8_t  histIdx = 0;
static Sample   rec[REC_PRE + REC_POST];
static uint8_t  recPost = 0;
static bool     recCapturing = false, recValid = false;
static Element  recEl = EL_NONE;
static uint32_t recMs = 0;
static int16_t  dumpLine = -1;        // next record line to print, -1 = idle
static Sample   recBias;

static bool     meterOn = false;
static uint32_t meterAtMs = 0;
static float    peakDiff = 0;
static uint32_t stepMaxUs = 0, missedSamples = 0, linesDropped = 0;
static int8_t   outCache[40];         // last level written to each output pin

static QueueHandle_t msgQ, keyQ;
static TaskHandle_t controlTaskHandle = nullptr;
static esp_timer_handle_t sampleTimer = nullptr;

// ======================================================================
// Helpers
// ======================================================================

// Queues one log line for loop() to print. The control task never prints:
// a USB print can take tens of ms, and samples cannot wait for it.
static void post(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void post(const char *fmt, ...) {
  Msg msg;
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(msg.text, sizeof(msg.text), fmt, ap);
  va_end(ap);
  if (n >= (int)sizeof(msg.text)) msg.text[sizeof(msg.text) - 2] = '\n';
  if (xQueueSend(msgQ, &msg, 0) != pdTRUE) linesDropped++;
}

static const char *stateName(State s) {
  switch (s) {
    case ST_STARTING:  return byHand ? "BY HAND" : "STARTING";
    case ST_SOURCE:    return "WAITING FOR 24 VAC";
    case ST_NORMAL:    return "NORMAL";
    case ST_ISOLATING: return "ISOLATING";
    case ST_TRIPPED:   return "TRIPPED";
    case ST_LOCKOUT:   return "LOCKOUT";
    case ST_TEST:      return "TEST";
    case ST_CLOSING:   return "CLOSING";
    default:           return "FAILED";
  }
}

static const char *elName(Element e) {
  switch (e) {
    case EL_87:     return "87 differential";
    case EL_50:     return "50 overcurrent";
    case EL_27:     return "27 open conductor";
    case EL_MANUAL: return "by command";
    default:        return "none";
  }
}

static const char *resetName(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:  return "power-up or EN button";
    case ESP_RST_EXT:      return "external reset pin";
    case ESP_RST_SW:       return "software restart";
    case ESP_RST_PANIC:    return "crash (panic)";
    case ESP_RST_INT_WDT:  return "interrupt watchdog";
    case ESP_RST_TASK_WDT: return "task watchdog";
    case ESP_RST_WDT:      return "other watchdog";
    case ESP_RST_DEEPSLEEP:return "deep sleep wake";
    case ESP_RST_BROWNOUT: return "brownout";
    case ESP_RST_SDIO:     return "SDIO";
    default:               return "unknown";
  }
}

static const char *openClosed(bool closed) { return closed ? "closed" : "open"; }

static void setOut(uint8_t pin, bool high) {
  if (outCache[pin] != (int8_t)high) {
    digitalWrite(pin, high ? HIGH : LOW);
    outCache[pin] = (int8_t)high;
  }
}

static void enter(State s, uint32_t nowMs) {
  state = s;
  stateSinceMs = nowMs;
}

// Drives a switch toward closed or open. Every switch closes with its coil on
// (pole 1 COM-NO), so a coil that loses its drive opens its switch.
static void command(Switch &s, bool closed) {
  setOut(s.drvPin, closed);
  s.cmdClosed = closed;
  s.mismatch = false;   // the 200 ms check restarts from the new command
}

static void initInput(Input &in, uint8_t pin, uint8_t settle, uint32_t nowUs) {
  in.pin = pin;
  in.settle = settle;
  in.raw = digitalRead(pin) == LOW;
  in.state = in.raw;
  in.count = 0;
  in.stable = 255;
  in.rawSinceUs = nowUs;
}

// Returns true once per change of the settled state.
static bool readInput(Input &in, uint32_t nowUs) {
  bool r = digitalRead(in.pin) == LOW;
  if (r != in.raw) {
    in.raw = r;
    in.rawSinceUs = nowUs;
    in.count = 0;
    in.stable = 0;
    return false;
  }
  if (in.stable < 255) in.stable++;
  if (in.state == in.raw) return false;
  if (++in.count < in.settle) return false;
  in.state = in.raw;
  return true;
}

// True once the contact has read 'closed' steadily for its settle time, as
// read now. A switching step confirms with this rather than the debounced
// state, which can still hold a reading from before the command.
static bool steady(const Input &in, bool closed) {
  return in.raw == closed && in.stable >= in.settle;
}

static float med3(float a, float b, float c) {
  return fmaxf(fminf(a, b), fminf(fmaxf(a, b), c));
}

// RMS of the AC part of one cycle of a[i] + sign * b[i] (b may be null).
// The cycle's own average is the DC bias (1.32 V on BIAS), so it is taken
// out here instead of being calibrated.
static float acRms(const float *a, const float *b, float sign, float &mean) {
  float s = 0;
  for (uint8_t i = 0; i < N; i++) s += b ? a[i] + sign * b[i] : a[i];
  mean = s / N;
  float q = 0;
  for (uint8_t i = 0; i < N; i++) {
    float d = (b ? a[i] + sign * b[i] : a[i]) - mean;
    q += d * d;
  }
  return sqrtf(q / N);
}

static void measure() {
  // CT1 and CT2 back to back, so the two currents are one conversion apart
  uint32_t mvSend = 0, mvRecv = 0, mvV = 0;
  for (uint8_t k = 0; k < ADC_READS; k++) {
    mvSend += analogReadMilliVolts(PIN_I_SEND);
    mvRecv += analogReadMilliVolts(PIN_I_RECV);
    mvV    += analogReadMilliVolts(PIN_V_RECV);
  }
  float s = (float)mvSend / ADC_READS * (CT1_TRIM / CT_MV_PER_A);
  float r = (float)mvRecv / ADC_READS * (CT2_TRIM / CT_MV_PER_A);
  float v = (float)mvV / ADC_READS * (VT_TRIM / VT_MV_PER_V);
  latest = { s, r, v };

  // bias for the fault record: a 0.5 s average, steady through any fault
  if (!biasSet) {
    bias = latest;
    biasSet = true;
  }
  bias.iSend += (s - bias.iSend) / 1024;
  bias.iRecv += (r - bias.iRecv) / 1024;
  bias.vRecv += (v - bias.vRecv) / 1024;

  bufSend[bufIdx] = med3(s, prev1.iSend, prev2.iSend);
  bufRecv[bufIdx] = med3(r, prev1.iRecv, prev2.iRecv);
  bufV[bufIdx]    = med3(v, prev1.vRecv, prev2.vRecv);
  prev2 = prev1;
  prev1 = latest;
  bufIdx = (bufIdx + 1) % N;
  if (bufFill < N) bufFill++;

  float mean;
  m.iSend = acRms(bufSend, nullptr, 0, mean);
  m.iRecv = acRms(bufRecv, nullptr, 0, mean);
  m.iDiff = acRms(bufSend, bufRecv, -1, mean);
  m.vRecv = acRms(bufV, nullptr, 0, mean);
}

static uint8_t pickupsInWindow(uint32_t nowMs) {
  uint8_t k = 0;
  for (uint8_t i = 0; i < pickups; i++) {
    if (nowMs - pickupAt[i] < LOCKOUT_WINDOW_MS) pickupAt[k++] = pickupAt[i];
  }
  pickups = k;
  return k;
}

static uint8_t addPickup(uint32_t nowMs) {
  uint8_t k = pickupsInWindow(nowMs);
  if (k == LOCKOUT_PICKUPS) {          // full: drop the oldest
    for (uint8_t i = 1; i < k; i++) pickupAt[i - 1] = pickupAt[i];
    k--;
  }
  pickupAt[k++] = nowMs;
  pickups = k;
  return k;
}

// Returns the first element that picks up this sample.
static Element check(bool use87, bool use50, bool use27) {
  if (use87 && m.iDiff > DIFF_PICKUP_A) return EL_87;
  if (use27 && m.vRecv < OPEN_V_MAX && m.iSend < OPEN_I_MAX_A) return EL_27;
  if (use50 && m.iSend > OC_PICKUP_A) return EL_50;
  return EL_NONE;
}

// ======================================================================
// Watchdog
// ======================================================================

// Task watchdog with a panic, which resets the chip. The idle tasks the core
// already watches stay watched. Returns the timeout set, 0 if it failed.
static uint32_t startWatchdog() {
#if ESP_IDF_VERSION_MAJOR >= 5
  esp_task_wdt_config_t cfg = {};
  cfg.timeout_ms = WDT_TIMEOUT_MS;
  cfg.idle_core_mask = 0;
#if CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU0
  cfg.idle_core_mask |= 1u << 0;
#endif
#if CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU1
  cfg.idle_core_mask |= 1u << 1;
#endif
  cfg.trigger_panic = true;
  esp_err_t err = esp_task_wdt_reconfigure(&cfg);
  if (err == ESP_ERR_INVALID_STATE) err = esp_task_wdt_init(&cfg);   // the core had not started it
  return err == ESP_OK ? WDT_TIMEOUT_MS : 0;
#else
  // IDF 4.4 (core 2.x) takes whole seconds and reconfigures a running watchdog
  uint32_t s = (WDT_TIMEOUT_MS + 999) / 1000;
  return esp_task_wdt_init(s, true) == ESP_OK ? s * 1000 : 0;
#endif
}

// The task watchdog's interrupt calls this, if it is defined, just before it
// aborts: every coil off at once, instead of after the crash printout.
extern "C" void IRAM_ATTR esp_task_wdt_isr_user_handler(void) {
  REG_WRITE(GPIO_OUT_W1TC_REG, COIL_PINS_MASK);
}

// ======================================================================
// Fault record
// ======================================================================

static void startRecord(Element e, uint32_t nowMs) {
  if (dumpLine >= 0) {
    dumpLine = -1;
    post("DUMP stopped: new trip\n");
  }
  for (uint8_t i = 0; i < REC_PRE; i++) rec[i] = hist[(histIdx + i) % REC_PRE];   // oldest first
  recPost = 0;
  recCapturing = true;
  recValid = false;
  recEl = e;
  recMs = nowMs;
  recBias = bias;
}

static void recordSample() {
  const Sample &s = latest;
  if (recCapturing) {
    rec[REC_PRE + recPost] = s;
    if (++recPost >= REC_POST) {
      recCapturing = false;
      recValid = true;
      post("RECORD %u samples around the trip held: d prints them\n", (unsigned)(REC_PRE + REC_POST));
    }
  }
  hist[histIdx] = s;
  histIdx = (histIdx + 1) % REC_PRE;
}

static void startDump() {
  if (!recValid) {
    post("d: no fault record yet\n");
    return;
  }
  post("DUMP trip %s at t_ms=%lu. n=0 is the decision sample, %lu us apart\n",
       elName(recEl), (unsigned long)recMs, (unsigned long)SAMPLE_PERIOD_US);
  post("n,t_ms,i_send_A,i_recv_A,v_recv_V\n");
  dumpLine = 0;
}

// Two lines per sample at most, and only while the log queue has room, so
// a dump never crowds out a protection message.
static void serviceDump() {
  for (uint8_t k = 0; k < 2 && dumpLine >= 0; k++) {
    if (uxQueueSpacesAvailable(msgQ) < 8) return;
    const Sample &s = rec[dumpLine];
    int n = dumpLine - REC_PRE;
    post("%d,%.2f,%.4f,%.4f,%.2f\n", n, (float)n * (SAMPLE_PERIOD_US / 1000.0f),
         s.iSend - recBias.iSend, s.iRecv - recBias.iRecv, s.vRecv - recBias.vRecv);
    if (++dumpLine >= REC_PRE + REC_POST) {
      dumpLine = -1;
      post("DUMP end\n");
    }
  }
}

// ======================================================================
// Trip and isolation
// ======================================================================

static void trip(Element e, bool counts, uint32_t nowUs, uint32_t nowMs) {
  // The trip path: both coils off and TRIP high before anything is formatted.
  bool cmd1 = sw[0].cmdClosed, cmd2 = sw[1].cmdClosed;
  command(sw[0], false);
  command(sw[1], false);
  setOut(PIN_TRIP_OUT, true);

  tripCmdClosed[0] = cmd1;
  tripCmdClosed[1] = cmd2;
  for (uint8_t i = 0; i < 2; i++) tripReadOpen[i] = !sw[i].status.state;
  tripEl = e;
  tripCounts = counts;
  tripFrom = state;
  tripUs = nowUs;
  tripMs = nowMs;
  startRecord(e, nowMs);
  enter(ST_ISOLATING, nowMs);

  unsigned long t = (unsigned long)nowMs;
  if (tripFrom == ST_TEST && e == EL_27) {
    post("TEST failed t_ms=%lu: V_recv %.1f V < %.1f V after one cycle (open conductor, or no 24 VAC)\n",
         t, m.vRecv, OPEN_V_MAX);
  } else if (tripFrom == ST_TEST) {
    post("TEST failed t_ms=%lu: %s picked up, the fault is still there\n", t, elName(e));
  } else if (tripFrom == ST_SOURCE) {
    post("START failed t_ms=%lu: %s picked up with S1 closed and S2 open: a fault between S1 and S2\n",
         t, elName(e));
  } else if (e == EL_87) {
    post("TRIP 87 differential t_ms=%lu: I_diff %.3f A > %.2f A\n", t, m.iDiff, DIFF_PICKUP_A);
  } else if (e == EL_50) {
    post("TRIP 50 overcurrent t_ms=%lu: I_send %.3f A > %.2f A\n", t, m.iSend, OC_PICKUP_A);
  } else if (e == EL_27) {
    post("TRIP 27 open conductor t_ms=%lu: V_recv %.1f V < %.1f V, I_send %.3f A < %.3f A\n",
         t, m.vRecv, OPEN_V_MAX, m.iSend, OPEN_I_MAX_A);
    post("  (an open conductor, or 24 VAC lost upstream: the only VT is at the receiving end)\n");
  } else {
    post("TRIP by command t_ms=%lu: not counted as a pickup\n", t);
  }
  post("  I_send %.3f A  I_recv %.3f A  I_diff %.3f A  V_recv %.1f V\n",
       m.iSend, m.iRecv, m.iDiff, m.vRecv);

  if (e == EL_87 && m.iSend > 0.05f && m.iRecv > 0.05f) {
    float mean;
    float iSum = acRms(bufSend, bufRecv, 1, mean);
    if (iSum < 0.5f * m.iDiff) {
      post("  I_send and I_recv are opposite in phase: one CT pair is probably reversed (layout page 4, check 5)\n");
    }
  }
}

// Times from the decision to each status contact reading open. A switch that
// read open before the decision was already open; if it was also commanded
// closed, its coil had dropped out on its own.
static void reportIsolation() {
  bool before[2];
  float ms[2];
  for (uint8_t i = 0; i < 2; i++) {
    int32_t d = (int32_t)(sw[i].status.rawSinceUs - tripUs);
    ms[i] = (float)d / 1000.0f;
    before[i] = tripReadOpen[i] || d < 0;
    tripDropped[i] = before[i] && tripCmdClosed[i];
  }
  if (!before[0] && !before[1]) {
    post("ISOLATED S1 and S2 read open %.1f ms after the decision (S1 %.1f ms, S2 %.1f ms)\n",
         ms[0] > ms[1] ? ms[0] : ms[1], ms[0], ms[1]);
  } else if (!before[0]) {
    post("ISOLATED S1 reads open %.1f ms after the decision; S2 was already open\n", ms[0]);
  } else if (!before[1]) {
    post("ISOLATED S2 reads open %.1f ms after the decision; S1 was already open\n", ms[1]);
  } else {
    post("ISOLATED S1 and S2 were already open\n");
  }
  for (uint8_t i = 0; i < 2; i++) {
    if (tripDropped[i]) {
      post("  %s opened before the decision while commanded closed: its coil dropped out\n", sw[i].name);
    }
  }
}

// ======================================================================
// State machine, run once per sample
// ======================================================================

// Start-up: S1 closes, S2 waits for 24 VAC
static void startSource(uint32_t nowMs) {
  command(sw[0], true);
  s1Confirmed = false;
  srcTiming = false;
  enter(ST_SOURCE, nowMs);
  post("START t_ms=%lu: closing S1; S2 closes once V_recv holds %.0f V for %lu ms\n",
       (unsigned long)nowMs, SOURCE_V_MIN, (unsigned long)SOURCE_HOLD_MS);
}

static void startBranchReset(uint32_t nowMs) {
  command(sw[0], true);   // source end only; S2 stays open
  testSamples = 0;
  enter(ST_TEST, nowMs);
  post("BRANCH RESET t_ms=%lu: closing S1, S2 stays open; reading one cycle\n", (unsigned long)nowMs);
}

static bool switchesMatch() {
  for (const Switch &s : sw) {
    if (s.status.state != s.cmdClosed) return false;
  }
  return true;
}

static void runState(uint32_t nowUs, uint32_t nowMs, bool br, bool r86) {
  unsigned long t = (unsigned long)nowMs;
  bool brUsed = false, r86Used = false;

  switch (state) {
    case ST_STARTING: {
      if (byHand) {
        // switched by hand: 87 runs while either switch is closed; r runs the start-up
        if (sw[0].cmdClosed || sw[1].cmdClosed) {
          Element e = check(true, false, false);
          if (e != EL_NONE) {
            trip(e, true, nowUs, nowMs);
            break;
          }
        }
        if (br) {
          brUsed = true;
          byHand = false;
          command(sw[0], false);
          command(sw[1], false);
          startAtMs = nowMs + RESTART_MS;
          post("BY HAND ended t_ms=%lu: S1 and S2 open; start-up again in %lu ms\n", t, (unsigned long)RESTART_MS);
        }
        break;
      }
      // BIAS rail settling, or K1 and K2 dropping out after switching by hand
      if ((int32_t)(nowMs - startAtMs) >= 0) startSource(nowMs);
      break;
    }

    case ST_SOURCE: {
      // start-up: S1 closed, S2 open; waits as long as 24 VAC takes
      Element e = check(true, true, false);
      if (e != EL_NONE) {
        trip(e, true, nowUs, nowMs);
        break;
      }
      if (!s1Confirmed) {
        if (steady(sw[0].status, true)) {
          s1Confirmed = true;
          post("S1 closed t_ms=%lu: waiting for V_recv (24 VAC off, or an open conductor before the VT)\n", t);
        } else if (nowMs - stateSinceMs >= SWITCH_CONFIRM_MS) {
          command(sw[0], false);
          post("FAIL t_ms=%lu: S1 did not read closed within %lu ms of the start-up command.\n",
               t, (unsigned long)SWITCH_CONFIRM_MS);
          post("  Is the 5 V coil supply on? Then check K1, its driver and status wire. EN restarts\n");
          enter(ST_FAILED, nowMs);
        }
        break;
      }
      if (m.vRecv < SOURCE_V_MIN) {
        srcTiming = false;
      } else if (!srcTiming) {
        srcTiming = true;
        srcSinceMs = nowMs;
      } else if (nowMs - srcSinceMs >= SOURCE_HOLD_MS) {
        post("SOURCE t_ms=%lu: V_recv %.1f V for %lu ms, I_send %.3f A. Closing S2, 50 blocked for inrush\n",
             t, m.vRecv, (unsigned long)SOURCE_HOLD_MS, m.iSend);
        command(sw[1], true);
        closingFromStart = true;
        enter(ST_CLOSING, nowMs);
      }
      break;
    }

    case ST_NORMAL: {
      bool use50 = (int32_t)(nowMs - ocBlockUntilMs) >= 0;
      Element e = check(true, use50, true);
      if (e != EL_NONE) trip(e, true, nowUs, nowMs);
      break;
    }

    case ST_ISOLATING:
      if (steady(sw[0].status, false) && steady(sw[1].status, false)) {
        reportIsolation();
        if (tripCounts) {
          uint8_t n = addPickup(nowMs);
          post("PICKUP %u of %u in %lu s\n", n, LOCKOUT_PICKUPS, (unsigned long)(LOCKOUT_WINDOW_MS / 1000));
          if (n >= LOCKOUT_PICKUPS) {
            enter(ST_LOCKOUT, nowMs);
            post("LOCKOUT 86 t_ms=%lu: S1 and S2 stay open until RESET_86 (l), then BR_RESET (r)\n", t);
            break;
          }
        }
        if (tripDropped[0] || tripDropped[1]) {
          post("TRIPPED: a switch opened on its own first, not a line fault. Check the 5 V coil supply, then BR_RESET (r)\n");
        } else if (tripFrom == ST_TEST || tripFrom == ST_SOURCE || tripFrom == ST_STARTING) {
          post("TRIPPED: clear the fault, then BR_RESET (r)\n");
        } else if (tripEl == EL_87 || tripEl == EL_27) {
          post("RESTORE would start here (line-section fault), but no tie or CAN Pal is fitted: "
               "the load stays dark until BR_RESET (r)\n");
        } else if (tripEl == EL_50) {
          post("RESTORE blocked: fault past CT2, a tie would feed it. Clear it, then BR_RESET (r)\n");
        } else {
          post("TRIPPED: BR_RESET (r) closes the zone again\n");
        }
        enter(ST_TRIPPED, nowMs);
      } else if (nowMs - stateSinceMs >= SWITCH_CONFIRM_MS) {
        post("FAIL isolation not confirmed t_ms=%lu: S1 reads %s, S2 reads %s %lu ms after both coils went off.\n",
             t, openClosed(sw[0].status.state), openClosed(sw[1].status.state),
             (unsigned long)SWITCH_CONFIRM_MS);
        post("  Remove 24 VAC and check K1, K2: a welded contact, or a shorted Q1 holding a coil on\n");
        enter(ST_FAILED, nowMs);
      }
      break;

    case ST_TRIPPED:
      if (br) {
        brUsed = true;
        startBranchReset(nowMs);
      }
      break;

    case ST_LOCKOUT:
      if (br) {
        brUsed = true;
        post("BR_RESET refused t_ms=%lu: locked out, press RESET_86 (l) first\n", t);
      }
      if (r86) {
        r86Used = true;
        pickups = 0;
        enter(ST_TRIPPED, nowMs);
        post("RESET_86 t_ms=%lu: lockout cleared. S1 and S2 stay open until BR_RESET (r)\n", t);
      }
      break;

    case ST_TEST: {
      Element e = check(true, true, false);
      if (e != EL_NONE) {
        trip(e, true, nowUs, nowMs);
        break;
      }
      if (steady(sw[0].status, true)) {
        // S1 reads closed: one full cycle more, so the window holds only
        // samples taken with S1 closed
        if (++testSamples >= N) {
          if (m.vRecv < OPEN_V_MAX) {
            trip(EL_27, true, nowUs, nowMs);
          } else {
            post("TEST passed: I_diff %.3f A, V_recv %.1f V over one cycle. Closing S2, 50 blocked for inrush\n",
                 m.iDiff, m.vRecv);
            command(sw[1], true);
            closingFromStart = false;
            enter(ST_CLOSING, nowMs);
          }
        }
      } else if (nowMs - stateSinceMs >= SWITCH_CONFIRM_MS) {
        command(sw[0], false);
        post("FAIL t_ms=%lu: S1 did not read closed within %lu ms and is open again. "
             "Check K1, its driver and status wire, then BR_RESET (r)\n",
             t, (unsigned long)SWITCH_CONFIRM_MS);
        enter(ST_FAILED, nowMs);
      }
      break;
    }

    case ST_CLOSING: {
      Element e = check(true, false, true);
      if (e != EL_NONE) {
        trip(e, true, nowUs, nowMs);
        break;
      }
      if (steady(sw[1].status, true)) {
        ocBlockUntilMs = nowMs + INRUSH_BLOCK_MS;
        enter(ST_NORMAL, nowMs);
        peakDiff = 0;
        post("%s t_ms=%lu: S1 and S2 closed, ties open, protection armed; 50 blocked %lu ms more\n",
             closingFromStart ? "ARMED" : "NORMAL", t, (unsigned long)INRUSH_BLOCK_MS);
      } else if (nowMs - stateSinceMs >= SWITCH_CONFIRM_MS) {
        command(sw[0], false);
        command(sw[1], false);
        post("FAIL t_ms=%lu: S2 did not read closed within %lu ms; S1 and S2 open again. "
             "Check K2, its driver and status wire, then BR_RESET (r)\n",
             t, (unsigned long)SWITCH_CONFIRM_MS);
        enter(ST_FAILED, nowMs);
      }
      break;
    }

    case ST_FAILED:
      if (br) {
        brUsed = true;
        if (!wdtOk) {
          post("BR_RESET refused t_ms=%lu: the watchdog is not running, so S1 and S2 stay open\n", t);
        } else if (switchesMatch()) {
          enter(ST_TRIPPED, nowMs);
          post("FAIL cleared t_ms=%lu: every switch reads as commanded. BR_RESET (r) again to close\n", t);
        } else {
          post("BR_RESET refused t_ms=%lu: S1 reads %s, S2 reads %s (both commanded open)\n",
               t, openClosed(sw[0].status.state), openClosed(sw[1].status.state));
        }
      }
      break;
  }

  if (br && !brUsed) post("BR_RESET ignored t_ms=%lu: zone is %s\n", t, stateName(state));
  if (r86 && !r86Used) post("RESET_86 ignored t_ms=%lu: not locked out\n", t);
}

// In the steady states every switch has to read as commanded; a mismatch
// held SWITCH_CONFIRM_MS raises FAIL until it clears. Switching steps check
// their own switch and time out the same way.
static void monitorSwitches(uint32_t nowMs) {
  bool settledState = state == ST_STARTING || (state == ST_SOURCE && s1Confirmed) ||
                      state == ST_NORMAL || state == ST_TRIPPED || state == ST_LOCKOUT;
  for (Switch &s : sw) {
    if (!settledState) {
      s.mismatch = false;
      continue;
    }
    bool bad = s.status.state != s.cmdClosed;
    if (!bad) {
      if (s.alarm) post("OK %s reads %s again t_ms=%lu\n", s.name, openClosed(s.cmdClosed), (unsigned long)nowMs);
      s.mismatch = false;
      s.alarm = false;
    } else if (!s.mismatch) {
      s.mismatch = true;
      s.mismatchSinceMs = nowMs;
    } else if (!s.alarm && nowMs - s.mismatchSinceMs >= SWITCH_CONFIRM_MS) {
      s.alarm = true;
      post("FAIL %s commanded %s but reads %s t_ms=%lu: check the relay, its driver, its coil supply and pole 2 wiring\n",
           s.name, openClosed(s.cmdClosed), openClosed(s.status.state), (unsigned long)nowMs);
    }
  }
}

static void updateOutputs(uint32_t nowMs) {
  bool slow = (nowMs / 500) & 1;
  bool fast = (nowMs / 125) & 1;
  bool starting = state == ST_STARTING || state == ST_SOURCE;
  bool normal = state == ST_NORMAL || (starting && slow) ||
                ((state == ST_TEST || state == ST_CLOSING) && fast);
  bool tripped = !(starting || state == ST_NORMAL || (state == ST_CLOSING && closingFromStart));
  bool fail = state == ST_FAILED;
  for (const Switch &s : sw) fail = fail || s.alarm;
  setOut(PIN_LED_NORMAL, normal);
  setOut(PIN_LED_TRIP, tripped);
  setOut(PIN_TRIP_OUT, tripped);
  setOut(PIN_LED_86, state == ST_LOCKOUT);
  setOut(PIN_LED_FAIL, fail);
}

// ======================================================================
// Terminal keys and status
// ======================================================================

static void printStatus(uint32_t nowMs) {
  post("STATUS zone %c %s for %.1f s, t_ms=%lu\n", ZONE, stateName(state),
       (nowMs - stateSinceMs) / 1000.0f, (unsigned long)nowMs);
  post("  S1 %s (cmd %s)  S2 %s (cmd %s)  T_AB %s  T_AD %s\n",
       openClosed(sw[0].status.state), openClosed(sw[0].cmdClosed),
       openClosed(sw[1].status.state), openClosed(sw[1].cmdClosed),
       openClosed(sw[2].status.state), openClosed(sw[3].status.state));
  post("  I_send %.3f A  I_recv %.3f A  I_diff %.3f A (NORMAL peak %.3f)  V_recv %.1f V  %.1f VA\n",
       m.iSend, m.iRecv, m.iDiff, peakDiff, m.vRecv, m.vRecv * m.iRecv);
  const char *e50 = "off", *e27 = "off", *e87 = "off";
  if (state == ST_STARTING) {
    e87 = byHand && (sw[0].cmdClosed || sw[1].cmdClosed) ? "on" : "off";
  } else if (state == ST_SOURCE) {
    e87 = "on";
    e50 = "on";
  } else if (state == ST_NORMAL) {
    e87 = "on";
    e27 = "on";
    e50 = (int32_t)(nowMs - ocBlockUntilMs) >= 0 ? "on" : "blocked";
  } else if (state == ST_TEST) {
    e87 = "on";
    e50 = "on";
    e27 = "end of cycle";
  } else if (state == ST_CLOSING) {
    e87 = "on";
    e27 = "on";
    e50 = "blocked";
  }
  post("  87 %s  50 %s  27 %s  pickups %u of %u in %lu s\n", e87, e50, e27,
       pickupsInWindow(nowMs), LOCKOUT_PICKUPS, (unsigned long)(LOCKOUT_WINDOW_MS / 1000));
  post("  step max %lu us of %lu us, missed samples %lu, log lines dropped %lu\n",
       (unsigned long)stepMaxUs, (unsigned long)SAMPLE_PERIOD_US,
       (unsigned long)missedSamples, (unsigned long)linesDropped);
  if (wdtOk) post("  watchdog %lu ms; last reset: %s\n", (unsigned long)wdtMs, resetName(resetWhy));
  else       post("  watchdog OFF; last reset: %s\n", resetName(resetWhy));
  peakDiff = 0;
}

static void manualSwitch(uint8_t i, uint32_t nowMs) {
  char key = (char)('1' + i);
  if (state != ST_STARTING && state != ST_SOURCE) {
    post("%c ignored: S1 and S2 move by hand only before the zone arms\n", key);
    return;
  }
  if (nowMs < SETTLE_MS) {
    post("%c ignored: the BIAS rail is still settling; try again from t_ms=%lu\n", key, (unsigned long)SETTLE_MS);
    return;
  }
  if (!byHand) {
    byHand = true;
    enter(ST_STARTING, nowMs);
    post("BY HAND t_ms=%lu: start-up held. 1 and 2 switch S1 and S2; 87 runs while either is closed.\n",
         (unsigned long)nowMs);
    post("  r opens both and runs the start-up again\n");
  }
  Switch &s = sw[i];
  command(s, !s.cmdClosed);
  post("%s commanded %s, coil %s: its S LED should go %s and GPIO%u read %s\n",
       s.name, openClosed(s.cmdClosed), s.cmdClosed ? "on" : "off",
       s.cmdClosed ? "on" : "out", (unsigned)s.status.pin, s.cmdClosed ? "low" : "high");
}

static void handleKey(char c, uint32_t nowUs, uint32_t nowMs, bool &br, bool &r86) {
  switch (c) {
    case '?':           printStatus(nowMs); break;
    case 'm': case 'M':
      meterOn = !meterOn;
      meterAtMs = nowMs;
      peakDiff = 0;
      post(meterOn ? "METER on, a line every 500 ms\n" : "METER off\n");
      break;
    case 't': case 'T':
      if (state == ST_NORMAL) trip(EL_MANUAL, false, nowUs, nowMs);
      else post("t ignored: zone is %s, trips by command only from NORMAL\n", stateName(state));
      break;
    case 'r': case 'R': br = true; break;
    case 'l': case 'L': r86 = true; break;
    case 'd': case 'D': startDump(); break;
    case '1':           manualSwitch(0, nowMs); break;
    case '2':           manualSwitch(1, nowMs); break;
    default:            break;   // newlines and anything else
  }
}

// ======================================================================
// Control task: one call per sample
// ======================================================================

static void controlStep() {
  uint32_t nowUs = micros();
  uint32_t nowMs = millis();

  measure();
  for (Switch &s : sw) readInput(s.status, nowUs);
  bool br  = readInput(btnBr, nowUs) && btnBr.state;
  bool r86 = readInput(btn86, nowUs) && btn86.state;
  char c;
  while (xQueueReceive(keyQ, &c, 0) == pdTRUE) handleKey(c, nowUs, nowMs, br, r86);

  if (bufFill >= N) {
    // peak I_diff on the healthy, energized line: the standing difference
    // CAP-M2-18 asks for
    if (state == ST_NORMAL && m.iDiff > peakDiff) peakDiff = m.iDiff;
    runState(nowUs, nowMs, br, r86);
  }
  monitorSwitches(nowMs);
  recordSample();
  serviceDump();
  if (meterOn && nowMs - meterAtMs >= METER_PERIOD_MS) {
    meterAtMs = nowMs;
    post("METER I_send %.3f  I_recv %.3f  I_diff %.3f (NORMAL peak %.3f) A  V_recv %.1f V  %.1f VA\n",
         m.iSend, m.iRecv, m.iDiff, peakDiff, m.vRecv, m.vRecv * m.iRecv);
    peakDiff = 0;
  }
  updateOutputs(nowMs);

  uint32_t dt = micros() - nowUs;
  if (dt > stepMaxUs) stepMaxUs = dt;
}

static void controlTask(void *) {
  for (;;) {
    uint32_t n = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    if (n > 1) missedSamples += n - 1;
    controlStep();
    if (wdtOk) esp_task_wdt_reset();   // a step that never ends, or no more samples: reset
  }
}

// esp_timer callback: wakes the control task every SAMPLE_PERIOD_US
static void onSampleTimer(void *) {
  if (controlTaskHandle != nullptr) xTaskNotifyGive(controlTaskHandle);
}

// ======================================================================
// Setup and loop
// ======================================================================

void setup() {
  // Outputs first, all low: every coil off, so S1, S2 and the ties are open;
  // TRIP low, LEDs off.
  memset(outCache, -1, sizeof(outCache));
  const uint8_t outs[] = { PIN_DRV_S1, PIN_DRV_S2, PIN_DRV_TAB, PIN_DRV_TAD, PIN_TRIP_OUT,
                           PIN_LED_NORMAL, PIN_LED_TRIP, PIN_LED_86, PIN_LED_FAIL };
  for (uint8_t p : outs) {
    digitalWrite(p, LOW);
    pinMode(p, OUTPUT);
    setOut(p, false);
  }
  pinMode(PIN_STAT_S1, INPUT_PULLUP);
  pinMode(PIN_STAT_S2, INPUT_PULLUP);
  pinMode(PIN_STAT_TAB, INPUT_PULLUP);
  pinMode(PIN_STAT_TAD, INPUT_PULLUP);
  pinMode(PIN_BR_RESET, INPUT_PULLUP);
  pinMode(PIN_RESET_86, INPUT);          // input only: the 10 kohm on the board pulls it up

  Serial.begin(SERIAL_BAUD);

  // 11 dB attenuation: the 0.15 to 2.45 V range the sensing front end is
  // built for (1.32 V bias, about +/-0.41 V at a 1.08 A fault). The first
  // read of each pin sets it up and loads its calibration: keep that out of
  // the sample loop.
  analogSetAttenuation(ADC_11db);
  for (uint8_t i = 0; i < 4; i++) {
    analogReadMilliVolts(PIN_I_SEND);
    analogReadMilliVolts(PIN_I_RECV);
    analogReadMilliVolts(PIN_V_RECV);
  }

  delay(10);   // let the pull-ups settle before the first reading
  uint32_t nowUs = micros();
  const char *names[4] = { "S1", "S2", "T_AB", "T_AD" };
  const uint8_t drv[4]  = { PIN_DRV_S1, PIN_DRV_S2, PIN_DRV_TAB, PIN_DRV_TAD };
  const uint8_t stat[4] = { PIN_STAT_S1, PIN_STAT_S2, PIN_STAT_TAB, PIN_STAT_TAD };
  for (uint8_t i = 0; i < 4; i++) {
    sw[i].name = names[i];
    sw[i].drvPin = drv[i];
    sw[i].cmdClosed = false;    // coils off: every switch open
    sw[i].mismatch = false;
    sw[i].alarm = false;
    initInput(sw[i].status, stat[i], CONTACT_SETTLE, nowUs);
  }
  // each button starts from its present reading, so one held at power-up is not a press
  initInput(btnBr, PIN_BR_RESET, BUTTON_SETTLE, nowUs);
  initInput(btn86, PIN_RESET_86, BUTTON_SETTLE, nowUs);

  delay(200);   // gives the serial monitor time to attach after a reset
  Serial.printf("\nSGTB M2 switchyard %c controller Rev 2.1\n", ZONE);
  Serial.printf("87 I_diff > %.2f A; 50 I_send > %.2f A (blocked %lu ms after S2 closes); "
                "27 V_recv < %.1f V and I_send < %.3f A; 86 after %u pickups in %lu s\n",
                DIFF_PICKUP_A, OC_PICKUP_A, (unsigned long)INRUSH_BLOCK_MS, OPEN_V_MAX, OPEN_I_MAX_A,
                LOCKOUT_PICKUPS, (unsigned long)(LOCKOUT_WINDOW_MS / 1000));
  Serial.printf("Drives  S1 16  S2 17  (ties 18, 19 held off)   Status  S1 25  S2 26  (ties 27, 14)\n");
  Serial.printf("Sensing CT1 36  CT2 39  VT 34, every %lu us, 32 samples per cycle\n",
                (unsigned long)SAMPLE_PERIOD_US);
  Serial.printf("LEDs    NORMAL 32  TRIP 33  86 23  FAIL 13   TRIP out 2   BR_RESET 4  RESET_86 35\n");
  Serial.printf("S1 and S2 are normally open. Start-up: S1 closes %lu ms after reset; S2 once V_recv holds %.0f V for %lu ms\n",
                (unsigned long)SETTLE_MS, SOURCE_V_MIN, (unsigned long)SOURCE_HOLD_MS);
  Serial.printf("Keys: ? status, m meter, t trip, r branch reset, l lockout reset, d record, "
                "1 2 S1 S2 by hand before arming\n");

  msgQ = xQueueCreate(32, sizeof(Msg));
  keyQ = xQueueCreate(16, sizeof(char));

  // The control task runs on core 1 above loop(): sampling, protection and
  // the switch outputs never wait for the USB terminal. It is the task the
  // watchdog watches.
  wdtMs = startWatchdog();
  xTaskCreatePinnedToCore(controlTask, "control", 8192, nullptr, 10, &controlTaskHandle, 1);
  wdtOk = wdtMs > 0 && esp_task_wdt_add(controlTaskHandle) == ESP_OK;

  // Only a power-up or the EN button runs the start-up
  resetWhy = esp_reset_reason();
  bool coldStart = resetWhy == ESP_RST_POWERON || resetWhy == ESP_RST_EXT;
  stateSinceMs = millis();
  if (wdtOk) {
    Serial.printf("Watchdog %lu ms: a control task that stops resets the board, and S1 and S2 open\n",
                  (unsigned long)wdtMs);
  } else {
    Serial.printf("FAIL the task watchdog did not start: S1 and S2 stay open\n");
    enter(ST_FAILED, millis());
  }
  Serial.printf("Last reset: %s\n", resetName(resetWhy));
  if (wdtOk && !coldStart) {
    Serial.printf("FAIL the last reset was not a power-up: S1 and S2 stay open. "
                  "BR_RESET (r) clears FAIL, a second press runs a branch reset; EN runs the start-up\n");
    enter(ST_FAILED, millis());
  }

  esp_timer_create_args_t args = {};
  args.callback = &onSampleTimer;
  args.arg = nullptr;
  args.dispatch_method = ESP_TIMER_TASK;
  args.name = "sample";
  if (esp_timer_create(&args, &sampleTimer) != ESP_OK ||
      esp_timer_start_periodic(sampleTimer, SAMPLE_PERIOD_US) != ESP_OK) {
    // nothing will run: take the control task off the watchdog so the board
    // does not reset over and over, and leave S1 and S2 open
    if (wdtOk) esp_task_wdt_delete(controlTaskHandle);
    wdtOk = false;
    Serial.printf("FAIL sample timer did not start: protection is off, S1 and S2 stay open\n");
  }
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    xQueueSend(keyQ, &c, 0);
  }
  Msg msg;
  while (xQueueReceive(msgQ, &msg, 0) == pdTRUE) Serial.print(msg.text);
  delay(1);
}
