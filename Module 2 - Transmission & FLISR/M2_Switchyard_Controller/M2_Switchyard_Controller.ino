/*
 * SGTB | Module 2 | Switchyard controller firmware
 * Rev 1.0 · December 3, 2026
 * Owner: Mathew Larsen · Citadel Grid Solutions · ELEC 421-81
 *
 * Board: ESP32-DevKitC-32E (ESP32-WROOM-32E), Arduino framework
 * Build: PlatformIO, env esp32dev (src/main.cpp), or Arduino IDE (.ino).
 *        Same code in both, on the 2.x and 3.x Arduino-ESP32 cores.
 * Sheets: M2 - Single Branch Breadboard Layout Rev 3, pages 3 and 4
 *         M2 - Single Branch Test Wiring Rev 2
 * This build: switchyard A, single-branch test. No signal runs between this
 *         board and the fault-injection board (CST-M2-06).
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
 *   A trip turns K1 and K2 on (S1 and S2 open) and raises TRIP in the same
 *   sample; both status contacts must then read open within 200 ms. Each
 *   protection trip is a pickup; 3 pickups in 60 s lock the zone out (86).
 *
 * Arming at power-up
 *   Nothing trips for the first second, while the BIAS rail settles. 87 then
 *   runs. 50 and 27 arm once V_RECV has held 20 V for 100 ms with S1 and S2
 *   reading closed, which also lets the transformer's inrush pass.
 *
 * Branch reset (BR_RESET button, or r)
 *   Closes S1 only (S2 stays open) and reads one cycle. 87 or 50 picking up,
 *   or V_RECV under 12 V at the end of the cycle, opens S1 again and counts a
 *   pickup. Otherwise S2 closes and the zone is NORMAL again.
 *   Refused in lockout: press RESET_86 (or l) first. RESET_86 clears the
 *   pickups and leaves S1 and S2 open.
 *
 * Switches
 *   S1 = K1, S2 = K2: TX2-5V with pole 1 COM-NC in the line, so a coil that is
 *   on holds its switch open. Pole 2 COM-NC reports it: the GPIO reads LOW
 *   while the switch is closed (its S LED lit) and HIGH once it opens.
 *   A switch that disagrees with its command for 200 ms raises FAIL.
 *   Ties K5 (T_AB) and K6 (T_AD) are not fitted: their coils are held off and
 *   their status pins, pulled up, read open.
 *
 * Not in this build
 *   CAN restoration (no CAN Pal: GPIO21, 22 open) and the status link to
 *   Module 4 (GPIO15, 5 open). After a line-section trip the load stays dark
 *   until branch reset; the log says where restoration would have started.
 *
 * Zone LEDs
 *   NORMAL  on: armed, S1 and S2 closed. Slow blink: waiting to arm.
 *           Fast blink: branch reset under way.
 *   TRIP    on from a trip until S1 and S2 are closed again. TRIP out
 *           (GPIO2, Analog Discovery DIO4) follows it.
 *   86      on: locked out.
 *   FAIL    on: a switch has disagreed with its command for 200 ms, or a
 *           switching step did not complete.
 *
 * USB serial, 115200 baud. t_ms is ms since power-up.
 *   ?  status              m  meter line every 500 ms, on or off
 *   t  trip (NORMAL only)  r  branch reset          l  lockout reset
 *   d  print the last fault record: 64 samples before the trip, 64 after
 *   1, 2  open or close S1, S2 by hand, before arming only (coil checks)
 *
 * Behaviour to expect
 *   Switching 24 VAC off while armed trips on 27 and counts a pickup: with the
 *   only VT at the receiving end, a lost source looks like an open conductor.
 *   A fault past CT2 that is still there when branch reset closes S2 is
 *   cleared by 50 once its inrush block ends, about 100 ms later.
 *   S1 and S2 are normally closed, so resetting or unplugging this board
 *   closes them. A short still in place is tripped again by 87 one second
 *   after the board restarts, once the BIAS rail has settled.
 */

#include <Arduino.h>
#include <math.h>
#include <stdarg.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_timer.h"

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
const uint32_t INRUSH_BLOCK_MS = 100;    // 50 blocked this long after S2 closes

// 86 lockout
const uint8_t  LOCKOUT_PICKUPS   = 3;
const uint32_t LOCKOUT_WINDOW_MS = 60000;

// Every switching step must show on its status contact within this (CAP-M2-06)
const uint32_t SWITCH_CONFIRM_MS = 200;

// Arming
const uint32_t SETTLE_MS   = 1000;  // BIAS rail: 6 kohm and 47 uF, 0.28 s time constant
const float    ARM_V_MIN   = 20.0f; // V_RECV has to hold this ...
const uint32_t ARM_HOLD_MS = 100;   // ... for this long, with S1 and S2 closed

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
// Pins (layout Rev 3, page 3; same pins at switchyards B to D)
// ======================================================================

const uint8_t PIN_DRV_S1   = 16;   // K1 coil: HIGH = coil on = S1 open
const uint8_t PIN_DRV_S2   = 17;   // K2 coil
const uint8_t PIN_STAT_S1  = 25;   // K1 pole 2 NC: LOW = S1 closed
const uint8_t PIN_STAT_S2  = 26;   // K2 pole 2 NC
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

// ======================================================================
// Types and state
// ======================================================================

enum Element : uint8_t { EL_NONE, EL_87, EL_50, EL_27, EL_MANUAL };
enum State : uint8_t {
  ST_STARTING,   // waiting to arm; 87 runs after SETTLE_MS
  ST_NORMAL,     // armed, S1 and S2 closed
  ST_ISOLATING,  // tripped: waiting for both status contacts to read open
  ST_TRIPPED,    // S1 and S2 open, waiting for branch reset
  ST_LOCKOUT,    // 86: branch reset refused until lockout reset
  ST_TEST,       // branch reset: S1 closed, S2 open, reading one cycle
  ST_CLOSING,    // branch reset: closing S2, 50 blocked
  ST_FAILED      // a switch did not follow its command: stopped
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
  bool     coilOpens;   // true: normally closed section switch; false: tie end
  Input    status;      // true = contact closed
  bool     cmdClosed;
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
static bool     armTiming = false;
static uint32_t armSinceMs = 0;
static uint32_t ocBlockUntilMs = 0;
static uint16_t testSamples = 0;
static uint32_t pickupAt[LOCKOUT_PICKUPS];
static uint8_t  pickups = 0;

// the trip being handled
static Element  tripEl = EL_NONE;
static bool     tripCounts = false, tripInTest = false;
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
    case ST_STARTING:  return "STARTING";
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

// Drives a switch toward closed or open. Section switches open with the coil
// on; tie ends close with the coil on.
static void command(Switch &s, bool closed) {
  bool coilOn = s.coilOpens ? !closed : closed;
  setOut(s.drvPin, coilOn);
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
  // The trip path: both coils on and TRIP high before anything is formatted.
  command(sw[0], false);
  command(sw[1], false);
  setOut(PIN_TRIP_OUT, true);

  tripEl = e;
  tripCounts = counts;
  tripInTest = (state == ST_TEST);
  tripUs = nowUs;
  tripMs = nowMs;
  startRecord(e, nowMs);
  enter(ST_ISOLATING, nowMs);

  unsigned long t = (unsigned long)nowMs;
  if (tripInTest && e == EL_27) {
    post("TEST failed t_ms=%lu: V_recv %.1f V < %.1f V after one cycle (open conductor, or no 24 VAC)\n",
         t, m.vRecv, OPEN_V_MAX);
  } else if (tripInTest) {
    post("TEST failed t_ms=%lu: %s picked up, the fault is still there\n", t, elName(e));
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

// Times from the decision to each status contact reading open. A switch whose
// reading turned open before the decision was already open.
static void reportIsolation() {
  int32_t d1 = (int32_t)(sw[0].status.rawSinceUs - tripUs);
  int32_t d2 = (int32_t)(sw[1].status.rawSinceUs - tripUs);
  float t1 = (float)d1 / 1000.0f, t2 = (float)d2 / 1000.0f;
  if (d1 >= 0 && d2 >= 0) {
    post("ISOLATED S1 and S2 read open %.1f ms after the decision (S1 %.1f ms, S2 %.1f ms)\n",
         t1 > t2 ? t1 : t2, t1, t2);
  } else if (d1 >= 0) {
    post("ISOLATED S1 reads open %.1f ms after the decision; S2 was already open\n", t1);
  } else if (d2 >= 0) {
    post("ISOLATED S2 reads open %.1f ms after the decision; S1 was already open\n", t2);
  } else {
    post("ISOLATED S1 and S2 were already open\n");
  }
}

// ======================================================================
// State machine, run once per sample
// ======================================================================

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
      if (nowMs < SETTLE_MS) break;
      Element e = check(true, false, false);
      if (e != EL_NONE) {
        trip(e, true, nowUs, nowMs);
        break;
      }
      bool ready = sw[0].cmdClosed && sw[1].cmdClosed &&
                   sw[0].status.state && sw[1].status.state && m.vRecv >= ARM_V_MIN;
      if (!ready) {
        armTiming = false;
      } else if (!armTiming) {
        armTiming = true;
        armSinceMs = nowMs;
      } else if (nowMs - armSinceMs >= ARM_HOLD_MS) {
        ocBlockUntilMs = nowMs;
        enter(ST_NORMAL, nowMs);
        peakDiff = 0;
        post("ARMED t_ms=%lu: V_recv %.1f V  I_send %.3f A  I_recv %.3f A  I_diff %.3f A\n",
             t, m.vRecv, m.iSend, m.iRecv, m.iDiff);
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
        if (tripInTest) {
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
        post("FAIL isolation not confirmed t_ms=%lu: S1 reads %s, S2 reads %s %lu ms after the trip. "
             "Remove 24 VAC and check K1, K2\n",
             t, openClosed(sw[0].status.state), openClosed(sw[1].status.state),
             (unsigned long)SWITCH_CONFIRM_MS);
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
            enter(ST_CLOSING, nowMs);
          }
        }
      } else if (nowMs - stateSinceMs >= SWITCH_CONFIRM_MS) {
        command(sw[0], false);
        post("FAIL t_ms=%lu: S1 did not read closed within %lu ms and is open again. "
             "Check K1 and its status wire, then BR_RESET (r)\n",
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
        post("NORMAL t_ms=%lu: S1 and S2 closed, ties open, protection armed; 50 blocked %lu ms more\n",
             t, (unsigned long)INRUSH_BLOCK_MS);
      } else if (nowMs - stateSinceMs >= SWITCH_CONFIRM_MS) {
        command(sw[0], false);
        command(sw[1], false);
        post("FAIL t_ms=%lu: S2 did not read closed within %lu ms; S1 and S2 open again. "
             "Check K2 and its status wire, then BR_RESET (r)\n",
             t, (unsigned long)SWITCH_CONFIRM_MS);
        enter(ST_FAILED, nowMs);
      }
      break;
    }

    case ST_FAILED:
      if (br) {
        brUsed = true;
        if (switchesMatch()) {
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
  bool settledState = state == ST_STARTING || state == ST_NORMAL || state == ST_TRIPPED || state == ST_LOCKOUT;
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
      post("FAIL %s commanded %s but reads %s t_ms=%lu: check the relay, its driver and pole 2 wiring\n",
           s.name, openClosed(s.cmdClosed), openClosed(s.status.state), (unsigned long)nowMs);
    }
  }
}

static void updateOutputs(uint32_t nowMs) {
  bool slow = (nowMs / 500) & 1;
  bool fast = (nowMs / 125) & 1;
  bool normal = state == ST_NORMAL || (state == ST_STARTING && slow) ||
                ((state == ST_TEST || state == ST_CLOSING) && fast);
  bool tripped = state != ST_STARTING && state != ST_NORMAL;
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
    e87 = nowMs < SETTLE_MS ? "off" : "on";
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
  peakDiff = 0;
}

static void manualSwitch(uint8_t i) {
  if (state != ST_STARTING) {
    post("%c ignored: S1 and S2 move by hand only before arming\n", (char)('1' + i));
    return;
  }
  Switch &s = sw[i];
  command(s, !s.cmdClosed);
  armTiming = false;
  post("%s commanded %s, coil %s: its S LED should go %s and GPIO%u read %s\n",
       s.name, openClosed(s.cmdClosed), s.cmdClosed ? "off" : "on",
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
    case '1':           manualSwitch(0); break;
    case '2':           manualSwitch(1); break;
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
  // Outputs first, all low: K1 and K2 off (S1 and S2 closed), ties off,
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
    sw[i].coilOpens = i < 2;
    sw[i].cmdClosed = i < 2;    // coils off: sections closed, ties open
    sw[i].mismatch = false;
    sw[i].alarm = false;
    initInput(sw[i].status, stat[i], CONTACT_SETTLE, nowUs);
  }
  initInput(btnBr, PIN_BR_RESET, BUTTON_SETTLE, nowUs);
  initInput(btn86, PIN_RESET_86, BUTTON_SETTLE, nowUs);
  btnBr.state = false;          // a button held at power-up is not a press
  btn86.state = false;

  delay(200);   // gives the serial monitor time to attach after a reset
  Serial.printf("\nSGTB M2 switchyard %c controller Rev 1.0\n", ZONE);
  Serial.printf("87 I_diff > %.2f A; 50 I_send > %.2f A (blocked %lu ms after S2 closes); "
                "27 V_recv < %.1f V and I_send < %.3f A; 86 after %u pickups in %lu s\n",
                DIFF_PICKUP_A, OC_PICKUP_A, (unsigned long)INRUSH_BLOCK_MS, OPEN_V_MAX, OPEN_I_MAX_A,
                LOCKOUT_PICKUPS, (unsigned long)(LOCKOUT_WINDOW_MS / 1000));
  Serial.printf("Drives  S1 16  S2 17  (ties 18, 19 held off)   Status  S1 25  S2 26  (ties 27, 14)\n");
  Serial.printf("Sensing CT1 36  CT2 39  VT 34, every %lu us, 32 samples per cycle\n",
                (unsigned long)SAMPLE_PERIOD_US);
  Serial.printf("LEDs    NORMAL 32  TRIP 33  86 23  FAIL 13   TRIP out 2   BR_RESET 4  RESET_86 35\n");
  Serial.printf("Arms once V_recv holds %.0f V for %lu ms with S1 and S2 closed\n",
                ARM_V_MIN, (unsigned long)ARM_HOLD_MS);
  Serial.printf("Keys: ? status, m meter, t trip, r branch reset, l lockout reset, d record, "
                "1 2 S1 S2 by hand before arming\n");

  msgQ = xQueueCreate(32, sizeof(Msg));
  keyQ = xQueueCreate(16, sizeof(char));
  stateSinceMs = millis();

  // The control task runs on core 1 above loop(): sampling, protection and
  // the switch outputs never wait for the USB terminal.
  xTaskCreatePinnedToCore(controlTask, "control", 8192, nullptr, 10, &controlTaskHandle, 1);

  esp_timer_create_args_t args = {};
  args.callback = &onSampleTimer;
  args.arg = nullptr;
  args.dispatch_method = ESP_TIMER_TASK;
  args.name = "sample";
  if (esp_timer_create(&args, &sampleTimer) != ESP_OK ||
      esp_timer_start_periodic(sampleTimer, SAMPLE_PERIOD_US) != ESP_OK) {
    Serial.printf("FAIL sample timer did not start: protection is off\n");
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
