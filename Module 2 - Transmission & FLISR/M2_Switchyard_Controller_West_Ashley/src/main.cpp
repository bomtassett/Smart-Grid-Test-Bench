/*
 * SGTB | Module 2 | Switchyard controller firmware
 * Switchyard A, West Ashley (branch A, SY1) · Rev 1 · November 17, 2026
 * Owner: Mathew Larsen · Citadel Grid Solutions · ELEC 421-81
 *
 * Board: ESP32-DevKitC-32E (ESP32-WROOM-32E), Arduino framework, core 3.x
 * Build: PlatformIO, env esp32dev.
 *
 * Source of every value: SGTB Design Report, November 3, 2026
 *   Appendix F, Module 2  Tables F.M2.2 to F.M2.16, Figures F.M2.2 to F.M2.10
 *   Appendix E, ICD-4     status frame, TRIP line, reason codes, timing
 *   Appendix C            CAP-M2-10 to CAP-M2-25
 * Where the report leaves something open, the choice made here is marked
 * PROPOSED and listed in README.md.
 *
 * What it does
 *   Protection, on every sample (1920 samples/s, one-cycle sliding RMS):
 *     87  I_diff > 0.20 A                         line-section fault
 *     50  I_send > 0.65 A, blocked 100 ms after a cold close
 *     27  V_recv < 12 V and I_send < 0.042 A      open conductor
 *   A pickup opens S1 and S2 in the same sample and raises the TRIP line.
 *   No message is in the trip path (CAP-M2-15).
 *   Isolation check (S1, S2 aux open within 200 ms), 86 lockout (3 pickups,
 *   cleared after 60 s back in normal), restoration through one tie over
 *   CAN with ring neighbors B and D, the donor role for a neighbor, return
 *   to normal on branch reset, ICD-4 frames to the Module 4 node, and a
 *   5.0 s post-fault record (Figures F.M2.6 to F.M2.10).
 *
 * Relay outputs: GPIO high = coil on (2N3904 per coil, Table F.M2.10).
 *   All four switches are NO: coil on = switch closed. CHANGED from the
 *   report, which has S1 and S2 NC (closed with the coil off).
 *   Coils off = every switch open: the state at power-up, at any restart,
 *   and on loss of the relay rail.
 *
 * Power-up (PROPOSED; replaces "sections closed at power-up"):
 *   1. Every coil off. Wait for the sampler to settle (two cycles).
 *   2. A trip or 86 lockout saved in flash before the restart keeps S1 and
 *      S2 open until the operator resets it, as after any trip.
 *   3. Otherwise close S1 with 87 live and S2 still open.
 *   4. Once V_recv >= 21.6 V for 100 ms: arm protection, close S2 with the
 *      50 blocked 100 ms, check every aux contact, go to normal.
 *   An aux contact that reads closed with every coil off stops the sequence.
 *
 * Watchdog (PROPOSED): the sampler task and loop() must each check in
 *   within 1 s or the chip restarts, and setup() turns every coil off first.
 *
 * USB serial (115200 baud) logs every event. Keys:
 *   ?  status    b  branch reset    l  86 lockout reset    d  dump fault record
 */

#include <Arduino.h>
#include <Preferences.h>
#include <math.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/twai.h"
#include "esp_task_wdt.h"

// ======================================================================
// This switchyard
// ======================================================================

enum : uint8_t { SY_A = 0, SY_B = 1, SY_C = 2, SY_D = 3 };
const char SY_LETTER[4] = { 'A', 'B', 'C', 'D' };

const uint8_t     MY_ID   = SY_A;           // West Ashley = branch A = SY1
const char *const MY_NAME = "West Ashley";

// ======================================================================
// Settings (Table F.M2.16 unless marked)
// ======================================================================

// Protection elements
const float    PICKUP_87_A     = 0.20f;   // starting value: set above the healthy
                                          // difference measured at peak (CAP-M2-18)
const float    PICKUP_50_A     = 0.65f;   // starting value (CAP-M2-10)
const float    PICKUP_27_V     = 12.0f;   // 50% of 24 V (CAP-M2-11)
const float    PICKUP_27_I_A   = 0.042f;  // 10% of the 0.417 A feeder rating
const uint32_t INRUSH_BLOCK_MS = 100;     // 50 blocked after a cold close

// Supervision and lockout
const uint32_t SWITCH_CONFIRM_MS = 200;   // aux contacts must follow a command within this
const uint8_t  LOCKOUT_PICKUPS   = 3;     // 86 after 3 pickups in one zone
const uint32_t LOCKOUT_CLEAR_MS  = 60000; // count clears after 60 s back in normal

// Restoration
const float    FEEDER_RATING_VA = 10.0f;  // spare = 10 VA - measured demand
const uint32_t REPLY_WINDOW_MS  = 500;    // fixed window (Table F.M2.6)
const uint8_t  REQUEST_TRIES    = 3;      // first request plus up to two repeats
const uint32_t OFFER_HOLD_MS    = 1000;   // a neighbor waits 1 s for tie-close
const uint32_t DONOR_CONFIRM_MS = 200;    // donor: tie aux closed and bus checked
const uint32_t DONOR_WAIT_MS    = DONOR_CONFIRM_MS + 20;  // PROPOSED: +20 ms for CAN and loop
const float    BUS_OK_MIN_V     = 22.8f;  // 24 V -5% (ANSI C84.1 Range A)
const float    BUS_OK_MAX_V     = 25.2f;  // 24 V +5%
const uint32_t PARALLEL_MS      = 500;    // return-to-normal parallel

// PROPOSED: Figure F.M2.6 arms protection "once the section is energized"
// but gives no level. 90% of 24 V, held for 100 ms.
const float    ARM_V       = 21.6f;
const uint32_t ARM_HOLD_MS = 100;

// Relay driver polarity: 2N3904 low-side switch, GPIO high = coil on.
const bool RELAY_ACTIVE_HIGH = true;

// PROPOSED: the sampler task and loop() must each check in within this, or
// the chip restarts (coils off). Longer than the worst flash write, which
// stalls both cores, and than any one print in loop().
const uint32_t WDT_TIMEOUT_MS = 1000;

// ======================================================================
// Sensing (F.M2.2, Table F.M2.4)
// ======================================================================

const uint8_t  N           = 32;          // samples per 60 Hz cycle
const uint32_t TIMER_HZ    = 10000000;    // 10 MHz timer tick
const uint32_t TIMER_TICKS = 5208;        // 10 MHz / 5208 = 1920.1 samples/s

// 270 ohm burden on a 1000:1 CT = 270 mV rms per A; the VT path is 24 V
// through 12 k = 2 mA, 2 mA : 2 mA, 270 ohm = 22.5 mV rms per V. The
// anti-alias filter passes 0.997 at 60 Hz.
const float FILTER_GAIN_60HZ = 0.997f;
const float CT_MV_PER_A      = 270.0f * FILTER_GAIN_60HZ;
const float VT_MV_PER_V      = 22.5f * FILTER_GAIN_60HZ;
// Trims, set on the Demo 2 branch against a meter. CT2_TRIM also scales the
// CT2 samples inside I_diff, so it matches the two CT paths.
const float CT1_TRIM = 1.000f;
const float CT2_TRIM = 1.000f;
const float VT_TRIM  = 1.000f;

// Return-to-normal test: the one-cycle window is read 1.5 cycles after S1's
// aux contact closes, so it holds only samples taken with S1 closed.
const uint16_t TEST_SAMPLES = N + N / 2;

// Fault record: 5.0 s of post-fault samples at 1920 S/s (ICD-4.4.1, OI-28)
const uint16_t RECORD_SAMPLES = 9600;

// ======================================================================
// ICD-4 link and other timing
// ======================================================================

const uint32_t LINK_BAUD          = 115200;  // 8N1, 3.3 V
const uint32_t FRAME_HEARTBEAT_MS = 100;     // 10 Hz
const uint32_t FRAME_MIN_GAP_MS   = 5;       // a 32-byte frame takes 2.78 ms
const uint32_t NODE_STALE_MS      = 3000;
const uint32_t TRIP_PULSE_MS      = 20;      // PROPOSED: TRIP line pulse width
const uint32_t SERIAL_BAUD        = 115200;
const uint32_t BUTTON_DEBOUNCE_MS = 30;
const uint32_t AUX_DEBOUNCE_MS    = 3;       // contact bounce on the aux poles

// ======================================================================
// Pins
// ======================================================================

// From the report (Figures F.M2.3 and F.M2.4)
const uint8_t PIN_I_SEND   = 36;  // CT1, ADC1_0
const uint8_t PIN_I_RECV   = 39;  // CT2, ADC1_3
const uint8_t PIN_V_RECV   = 34;  // VT,  ADC1_6
const uint8_t PIN_LED_NORMAL = 32;
const uint8_t PIN_LED_TRIP   = 33;
const uint8_t PIN_LED_86     = 23;
const uint8_t PIN_LED_FAIL   = 13;
const uint8_t PIN_AUX_S1   = 25;  // K1 pole 2 COM-NO, LOW = S1 closed (was COM-NC)
const uint8_t PIN_AUX_S2   = 26;  // K2 pole 2 COM-NO, LOW = S2 closed (was COM-NC)
const uint8_t PIN_AUX_TAB  = 27;  // K5 pole 2 COM-NO, LOW = T_AB closed
const uint8_t PIN_AUX_TAD  = 14;  // K6 pole 2 COM-NO, LOW = T_AD closed
const uint8_t PIN_BR_RESET = 4;   // internal pull-up
const uint8_t PIN_RESET_86 = 35;  // input only: 10 k pull-up to 3V3 required

// PROPOSED: Table F.M2.12 leaves these as "[pin map]". Relays, CAN and the
// node link take the six free pins that are not boot strapping pins; the
// node UART and TRIP go on strapping pins whose boot level they match.
const uint8_t PIN_K1_S1    = 16;
const uint8_t PIN_K2_S2    = 17;
const uint8_t PIN_K5_TAB   = 18;
const uint8_t PIN_K6_TAD   = 19;
const uint8_t PIN_CAN_TX   = 21;  // TWAI TX to the CAN Pal
const uint8_t PIN_CAN_RX   = 22;  // TWAI RX from the CAN Pal
const uint8_t PIN_M4_TX    = 5;   // UART2 TX to the node; idles high like GPIO5's boot pull-up
const uint8_t PIN_M4_RX    = 15;  // UART2 RX from the node; its idle high keeps the boot log on
const uint8_t PIN_TRIP     = 2;   // TRIP to the node, idle low; the node must not pull it high

// ======================================================================
// Codes (ICD-4, Figure ICD-4.2 and Table ICD-4.5)
// ======================================================================

enum TripElement : uint8_t { TRIP_NONE = 0, TRIP_87 = 1, TRIP_50 = 2, TRIP_27 = 3 };
// ICD-4 TRIP_EVT is TripElement, plus 0x80 when the pickup came from a
// return-to-normal test (PROPOSED: the ICD names the field but no values).
const uint8_t TRIP_EVT_TEST_FLAG = 0x80;

enum FaultTypeCode : uint8_t {   // ICD-4 FAULT_TYPE
  FT_NONE = 0, FT_SHORT = 1, FT_OPEN = 2, FT_INTERMITTENT = 3, FT_OVERLOAD = 4,
};
enum FlisrCode : uint8_t {       // ICD-4 FLISR_STATE
  FS_NORMAL = 0, FS_TRIPPED = 1, FS_REQUESTING = 2, FS_RESTORED = 3,
  FS_DONOR = 4, FS_BLOCKED = 5, FS_LOCKOUT = 6,
};
enum Reason : uint8_t {          // ICD-4 REASON_CODE, RC-01 to RC-13
  RC_NONE = 0, RC01_NOT_ISOLATED, RC02_LOCKOUT, RC03_PAST_CT2, RC04_NO_REPLY,
  RC05_NO_CAPACITY, RC06_PARALLEL, RC07_OWN_TIE, RC08_RESTORE_FAILED,
  RC09_SWITCH_FAIL, RC10_DONOR, RC11_RESTORED, RC12_NORMAL, RC13_STOPPED,
};
const char *const RC_TEXT[] = {
  "none",
  "RC-01 blocked: fault not confirmed isolated",
  "RC-02 blocked: zone in 86 lockout",
  "RC-03 blocked: fault past CT2, wait for reset",
  "RC-04 blocked: no reply from the neighbors",
  "RC-05 blocked: no neighbor with enough spare capacity",
  "RC-06 blocked: closing would parallel two live feeders",
  "RC-07 blocked: own tie end did not close",
  "RC-08 blocked: restoration failed, tie reopened",
  "RC-09 switch failure: switch states do not match commands",
  "RC-10 donor: feeding a neighbor through the tie",
  "RC-11 restored",
  "RC-12 normal configuration: radial, ties open",
  "RC-13 stopped: operator check",
};
// ICD-4 ALARMS bits 0 to 4; bits 5 and 6 are PROPOSED for the
// "no reply from SY-x" alarm of Table F.M2.14, one per ring neighbor.
const uint8_t ALM_SWITCH_FAIL    = 1u << 0;
const uint8_t ALM_TIE_RELAY      = 1u << 1;
const uint8_t ALM_FAIL_LED       = 1u << 2;
const uint8_t ALM_86             = 1u << 3;
const uint8_t ALM_RESET_REFUSED  = 1u << 4;
const uint8_t ALM_NO_REPLY[2]    = { 1u << 5, 1u << 6 };

// ======================================================================
// Switches and ring neighbors
// ======================================================================

enum SwitchId : uint8_t { SW_S1 = 0, SW_S2 = 1, SW_TAB = 2, SW_TAD = 3, NUM_SW = 4 };
struct SwitchDef {
  const char *name;
  uint8_t     drivePin;
  uint8_t     auxPin;
  bool        normallyClosed;   // closed with the coil off (none here: all NO)
};
const SwitchDef SW[NUM_SW] = {
  { "S1",   PIN_K1_S1,  PIN_AUX_S1,  false },
  { "S2",   PIN_K2_S2,  PIN_AUX_S2,  false },
  { "T_AB", PIN_K5_TAB, PIN_AUX_TAB, false },
  { "T_AD", PIN_K6_TAD, PIN_AUX_TAD, false },
};

struct NeighborDef { uint8_t id; uint8_t tie; };
const NeighborDef NB[2] = { { SY_B, SW_TAB }, { SY_D, SW_TAD } };   // Figure F.M2.2
const uint8_t BOTH_NEIGHBORS = (uint8_t)((1u << SY_B) | (1u << SY_D));

int8_t neighborSlot(uint8_t id) {
  for (int8_t k = 0; k < 2; k++) {
    if (NB[k].id == id) return k;
  }
  return -1;
}

// ======================================================================
// CAN messages (PROPOSED: F.M2.7 says identifiers and layouts are not yet
// assigned). Identifier = base + sender ID; lower base = higher priority.
// ======================================================================

const uint32_t CAN_TIE_OPEN   = 0x100;  // [sender, other end, why]
const uint32_t CAN_TIE_CLOSE  = 0x110;  // [requester, donor, event]
const uint32_t CAN_TIE_CLOSED = 0x120;  // [donor, requester, ok, V_recv x10 lo, hi, event]
const uint32_t CAN_REPLY      = 0x130;  // [neighbor, requester, yes, spare x10 lo, hi, no-reason, event, k]
const uint32_t CAN_REQUEST    = 0x140;  // [requester, k, target mask, S_req x10 lo, hi, event]

enum NoReason : uint8_t {
  NO_NOT_ENERGIZED = 1, NO_TRIPPED = 2, NO_LOCKED_OUT = 3, NO_NO_SPARE = 4,
  NO_BUSY = 5, NO_STOPPED = 6,
};
enum TieOpenWhy : uint8_t { WHY_RETURN_TO_NORMAL = 0, WHY_RESTORE_FAILED = 1, WHY_DONOR_TRIPPED = 2 };

// ======================================================================
// States
// ======================================================================

enum ZoneState : uint8_t {
  Z_BOOT,           // power-up: every switch open, sampler settling
  Z_BOOT_CLOSE_S1,  // power-up: S1 commanded closed, S2 open
  Z_WAIT_BUS,       // power-up: S1 closed, 87 live, waiting for the section to be energized
  Z_NORMAL,        // radial, S1 and S2 closed, protection armed
  Z_ISOLATING,      // tripped: waiting for the S1 and S2 aux contacts to open
  Z_FAIL_ISOLATE,   // aux contacts did not open within 200 ms
  Z_REQUESTING,     // capability request windows
  Z_CLOSING_TIE,    // own tie end commanded closed
  Z_WAIT_DONOR,     // tie-close sent, waiting for the donor
  Z_ON_TIE,         // load fed through the tie until branch reset
  Z_BLOCKED,        // isolated, restoration blocked, waiting for branch reset
  Z_LOCKOUT,        // 86: restoration and branch reset blocked
  Z_RTN_CLOSE_S1,   // return to normal: S1 closing, S2 stays open
  Z_RTN_TEST,       // section tested from the source end
  Z_RTN_PARALLEL,   // S2 closed with the tie closed: 500 ms parallel
  Z_RTN_CHECK,      // every switch checked against its command
  Z_STOPPED,        // switch failure: operator check
};
const char *const ZONE_NAME[] = {
  "BOOT", "BOOT_CLOSE_S1", "WAIT_BUS", "NORMAL", "ISOLATING", "FAIL_TO_ISOLATE", "REQUESTING", "CLOSING_TIE",
  "WAIT_DONOR", "ON_TIE", "BLOCKED", "LOCKOUT_86", "RTN_CLOSE_S1", "RTN_TEST",
  "RTN_PARALLEL", "RTN_CHECK", "STOPPED",
};

enum DonorState : uint8_t { D_IDLE, D_OFFERED, D_CLOSING, D_FEEDING, D_OPENING, D_STOPPED };
const char *const DONOR_NAME[] = { "idle", "offered", "closing", "feeding", "opening", "stopped" };

// ======================================================================
// Shared between the sampler task and loop(), guarded by mux
// ======================================================================

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// PROT_SECTION: power-up with S1 closed and S2 open, 87 only.
enum ProtMode : uint8_t { PROT_OFF, PROT_ARMED, PROT_TEST, PROT_SECTION };
enum TestResult : uint8_t { TEST_RUNNING, TEST_PASSED, TEST_FAILED };

volatile uint8_t  protMode     = PROT_OFF;
volatile uint32_t block50Until = 0;       // millis() until which the 50 is blocked
volatile uint8_t  testResult   = TEST_RUNNING;
volatile uint16_t testSamples  = 0;
volatile bool     swCmdClosed[NUM_SW];    // commanded switch positions
volatile uint32_t tripPinAt    = 0;
volatile bool     tripPinHigh  = false;
volatile uint32_t overruns     = 0;       // samples lost because the task ran late

struct Meas {
  float iSend, iRecv, iDiff, vRecv, demandVA;
};
Meas measNow = { 0, 0, 0, 0, 0 };         // latest one-cycle values

struct TripEvent {
  bool     pending;
  bool     test;      // from a return-to-normal test
  uint8_t  element;
  uint32_t tMs;
  float    iSend, iRecv, iDiff, vRecv;
  float    sReq;      // demand of the last full cycle before the fault
};
TripEvent tripEv = {};

// Fault record, written by the sampler after a trip
int16_t  recBuf[RECORD_SAMPLES][4];       // I_send, I_recv, I_diff, V_recv in ADC mV
volatile bool     recActive   = false;
volatile bool     recComplete = false;
volatile uint16_t recCount    = 0;
uint32_t recTripMs = 0;
uint8_t  recElement = TRIP_NONE;
float    recBias[4] = { 0, 0, 0, 0 };     // window means at the trip, mV

TaskHandle_t samplerHandle = nullptr;
hw_timer_t  *sampleTimer   = nullptr;

// ======================================================================
// Loop state
// ======================================================================

ZoneState  zone       = Z_BOOT;
uint32_t   zoneSince  = 0;
DonorState donor      = D_IDLE;
uint32_t   donorSince = 0;

// Reported over ICD-4
uint8_t  tripEvt        = TRIP_NONE;
uint8_t  faultType      = FT_NONE;
uint8_t  reason         = RC_NONE;
uint8_t  alarms         = 0;
uint8_t  restoreDonorSy = 0;      // donor as SYn (1 = A ... 4 = D), 0 = none
uint32_t restoreMs      = 0;      // isolation to tie closure
bool     farEndClosed   = false;  // the other end of our tie is closed

// Trip, lockout, restoration
uint32_t tTrip = 0, tIsolated = 0;
bool     tripWasTest = false;
uint8_t  tripElement = TRIP_NONE;
float    sReq        = 0;         // pre-fault demand, VA
uint8_t  pickups     = 0;
uint32_t normalSince = 0;
uint32_t vOkSince    = 0;
bool     vOk         = false;

uint8_t  evSeq       = 0;         // my restoration event number
uint8_t  reqTry      = 0;
uint32_t windowStart = 0;
struct ReplyInfo { bool heard; bool yes; float spare; uint8_t why; };
ReplyInfo reply[2];
int8_t   donorSlot   = -1;        // neighbor chosen as donor
int8_t   zoneTie     = -1;        // neighbor slot of the tie this zone closed as requester
bool     rtnS2Closed = false;
uint32_t rtnS2At     = 0;

// Donor role
int8_t   donorFor       = -1;     // neighbor slot this switchyard is offering to or feeding
uint8_t  donorEvent     = 0;
uint16_t offeredSpare10 = 0;
uint32_t offerUntil     = 0;
uint32_t donorAuxAt     = 0;      // when the donor tie end's aux contact closed

// Aux contacts, debounced
struct AuxInput { bool closed; bool raw; bool settling; uint32_t rawSince; uint32_t edgeAt; };
AuxInput aux[NUM_SW];

// Buttons
struct Button { uint8_t pin; bool pressed; bool raw; uint32_t rawSince; };
Button btnBranch, btn86;

// ICD-4 link
uint16_t txSeq       = 0;
uint32_t lastFrameAt = 0;
uint32_t tChange     = 0;
bool     framePending = true;
uint8_t  lastSig[12];
uint8_t  nodeBuf[26];
uint8_t  nodeLen = 0;
struct NodeData { uint16_t seq; uint32_t tMs; float vSub, iSub, pSub, pLoad; uint16_t health; uint32_t at; bool valid; };
NodeData nodeData = {};

// CAN health
bool     canOk = false;
uint32_t canTxFail = 0;
uint32_t lastCanCheck = 0;
twai_state_t lastCanState = TWAI_STATE_STOPPED;

// ======================================================================
// Prototypes
// ======================================================================

void enterZone(ZoneState z, uint32_t now);
void enterDonor(DonorState d, uint32_t now);
void startRestoration(uint32_t now);
void startReturnToNormal(uint32_t now);
void block(uint8_t rc, uint32_t now);
void switchFailure(uint32_t now);
void abortDonor(uint32_t now, uint8_t why);
void printStatus();

// ======================================================================
// Small helpers
// ======================================================================

static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i)); }
static void putF(uint8_t *p, float f) { uint32_t u; memcpy(&u, &f, 4); put32(p, u); }
static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t get32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static float getF(const uint8_t *p) { uint32_t u = get32(p); float f; memcpy(&f, &u, 4); return f; }

// PROPOSED: ICD-4 says "CRC-16" without a variant. CRC-16/MODBUS (poly
// 0xA001 reflected, init 0xFFFF, low byte first), the one ICD-6 already uses.
uint16_t crc16(const uint8_t *d, size_t n) {
  uint16_t c = 0xFFFF;
  for (size_t i = 0; i < n; i++) {
    c ^= d[i];
    for (int b = 0; b < 8; b++) c = (c & 1) ? (uint16_t)((c >> 1) ^ 0xA001) : (uint16_t)(c >> 1);
  }
  return c;
}

uint16_t tenths(float x) {
  if (x <= 0) return 0;
  if (x > 6553.0f) return 65530;
  return (uint16_t)(x * 10.0f);   // rounds down: never offers more than it has
}

Meas readMeas() {
  portENTER_CRITICAL(&mux);
  Meas m = measNow;
  portEXIT_CRITICAL(&mux);
  return m;
}

void setProtMode(uint8_t m) {
  portENTER_CRITICAL(&mux);
  protMode = m;
  portEXIT_CRITICAL(&mux);
}

// The power-up close sequence is still running: the section is not in service.
bool booting() { return zone == Z_BOOT || zone == Z_BOOT_CLOSE_S1 || zone == Z_WAIT_BUS; }

// ======================================================================
// Relays
// ======================================================================

// Safe from the sampler task and from loop().
void setSwitch(uint8_t i, bool closed) {
  bool coilOn = SW[i].normallyClosed ? !closed : closed;
  uint32_t level = (coilOn == RELAY_ACTIVE_HIGH) ? 1 : 0;
  portENTER_CRITICAL(&mux);
  swCmdClosed[i] = closed;
  gpio_set_level((gpio_num_t)SW[i].drivePin, level);
  portEXIT_CRITICAL(&mux);
}

bool auxClosed(uint8_t i) { return aux[i].closed; }
bool switchMatches(uint8_t i) { return aux[i].closed == swCmdClosed[i]; }
bool allSwitchesMatch() {
  for (uint8_t i = 0; i < NUM_SW; i++) {
    if (!switchMatches(i)) return false;
  }
  return true;
}

// Reads the aux contacts with a debounce; edgeAt keeps the first edge.
void serviceAux(uint32_t now) {
  for (uint8_t i = 0; i < NUM_SW; i++) {
    AuxInput &a = aux[i];
    bool reading = digitalRead(SW[i].auxPin) == LOW;   // LOW = contact closed = switch closed
    if (reading != a.raw) {
      a.raw = reading;
      a.rawSince = now;
      if (!a.settling) {
        a.settling = true;
        a.edgeAt = now;
      }
    }
    if (a.settling && (now - a.rawSince) >= AUX_DEBOUNCE_MS) {
      a.settling = false;
      if (a.raw != a.closed) {
        a.closed = a.raw;
        Serial.printf("SWITCH %s %s t_ms=%lu\n", SW[i].name, a.closed ? "closed" : "open",
                      (unsigned long)a.edgeAt);
      }
    }
  }
}

// ======================================================================
// Trip state kept across restarts (NVS flash), PROPOSED
// ======================================================================

// A trip holds the section open until branch reset, and an 86 until the
// lockout reset, across a restart or power cycle too. A flash write stalls
// both cores (the sampler with them), so a save waits until the section is
// isolated with nothing timed running and the fault record is complete.
// Branch reset saves at once, before it closes anything.

Preferences store;
const uint8_t SAVED_VERSION = 1;
struct SavedState { uint8_t version, held, lockout, pickups, tripEvt, faultType; };
bool tripHeld  = false;   // a trip is waiting for branch reset
bool saveDirty = false;   // RAM has changed since the last save

void saveState() {
  SavedState s = { SAVED_VERSION, (uint8_t)(tripHeld ? 1 : 0), (uint8_t)(zone == Z_LOCKOUT ? 1 : 0),
                   pickups, tripEvt, faultType };
  saveDirty = false;
  if (store.putBytes("trip", &s, sizeof(s)) != sizeof(s)) Serial.printf("ALARM flash: trip state not saved\n");
}

bool saveAllowed() {
  bool z = zone == Z_ON_TIE || zone == Z_BLOCKED || zone == Z_LOCKOUT || zone == Z_FAIL_ISOLATE ||
           zone == Z_STOPPED;
  return z && (donor == D_IDLE || donor == D_STOPPED) && !recActive;
}

void servicePersist() {
  if (saveDirty && saveAllowed()) saveState();
}

// Called from setup() with every coil off and the aux contacts read. Picks
// the zone the controller starts in.
void restoreState() {
  if (!store.begin("m2-sy", false)) {
    Serial.printf("ALARM flash: NVS not available, a trip will not survive a restart\n");
    return;
  }
  SavedState s = {};
  if (!store.isKey("trip") || store.getBytes("trip", &s, sizeof(s)) != sizeof(s) ||
      s.version != SAVED_VERSION) {
    return;
  }
  pickups = s.pickups;   // the count still clears after 60 s in normal
  if (pickups > 0) Serial.printf("RESTART 86 count restored: %u pickup(s)\n", (unsigned)pickups);
  if (!s.held && !s.lockout) return;

  tripHeld  = true;
  tripEvt   = s.tripEvt;
  faultType = s.faultType;
  if (s.lockout) {
    alarms |= ALM_86;
    reason  = RC02_LOCKOUT;
    zone    = Z_LOCKOUT;
    Serial.printf("RESTART in 86 lockout: S1 and S2 held open. Lockout reset, then branch reset.\n");
  } else {
    reason = RC13_STOPPED;
    zone   = Z_BLOCKED;
    Serial.printf("RESTART after a trip: S1 and S2 held open. Branch reset returns to normal.\n");
  }
  if (!allSwitchesMatch()) {
    alarms |= ALM_SWITCH_FAIL;
    Serial.printf("ALARM switch failure at power-up: an aux contact reads closed with every coil off\n");
    if (zone != Z_LOCKOUT) {
      reason = RC09_SWITCH_FAIL;
      zone   = Z_STOPPED;
    }
  }
}

// ======================================================================
// Sampler: 1920 samples/s, protection on every sample
// ======================================================================

// Each channel's 1.32 V bias is tracked slowly (time constant 4096 samples,
// 2.1 s) and subtracted; the window holds what is left, in 1/16 mV. A slow
// tracker, unlike subtracting each window's own mean, keeps the detection
// times of Table F.M2.5: 87 in 7 samples, 50 in 15, 27 in 32.
const uint8_t  BIAS_SHIFT   = 12;
const uint16_t WARM_SAMPLES = 2 * N;   // one cycle seeds the bias, one fills the window

struct Window { int32_t y[N]; int64_t sumSq; };
Window wS, wR, wD, wV;
int32_t  biasS = 0, biasR = 0, biasV = 0;   // mV x 65536
int32_t  seedS = 0, seedR = 0, seedV = 0;
uint8_t  phase = 0;
uint16_t warm  = 0;
float    demandHist[2] = { 0, 0 };   // [0] last full cycle, [1] the cycle before it
const int32_t CT2_MATCH_Q15 = (int32_t)(CT2_TRIM / CT1_TRIM * 32768.0f + 0.5f);
const float K_I_SEND = CT1_TRIM / CT_MV_PER_A;
const float K_I_RECV = CT2_TRIM / CT_MV_PER_A;
const float K_V_RECV = VT_TRIM / VT_MV_PER_V;

static inline void pushWindow(Window &w, uint8_t k, int32_t y) {
  int32_t old = w.y[k];
  w.sumSq += (int64_t)y * y - (int64_t)old * old;
  w.y[k]   = y;
}

// One-cycle RMS of the window in mV.
static inline float rmsMv(const Window &w) {
  if (w.sumSq <= 0) return 0.0f;
  return sqrtf((float)w.sumSq / (float)N) / 16.0f;
}

// Updates the bias and returns the sample minus the bias, in 1/16 mV.
static inline int32_t debias(int32_t &bias16, int32_t x) {
  bias16 += ((x << 16) - bias16) >> BIAS_SHIFT;
  return (x << 4) - (bias16 >> 12);
}

static inline float biasMv(int32_t bias16) { return bias16 / 65536.0f; }

// Called by the sampler with the trip already acted on.
void latchTrip(uint8_t element, bool test, uint32_t now, const Meas &m) {
  portENTER_CRITICAL(&mux);
  if (!tripEv.pending) {
    tripEv.pending = true;
    tripEv.test    = test;
    tripEv.element = element;
    tripEv.tMs     = now;
    tripEv.iSend   = m.iSend;
    tripEv.iRecv   = m.iRecv;
    tripEv.iDiff   = m.iDiff;
    tripEv.vRecv   = m.vRecv;
    tripEv.sReq    = demandHist[1];
  }
  if (!recActive && !recComplete) {
    recActive  = true;
    recCount   = 0;
    recTripMs  = now;
    recElement = element;
    recBias[0] = biasMv(biasS);
    recBias[1] = biasMv(biasR);
    recBias[2] = biasMv(biasS) - biasMv(biasR) * (CT2_MATCH_Q15 / 32768.0f);
    recBias[3] = biasMv(biasV);
  }
  portEXIT_CRITICAL(&mux);
}

void raiseTripLine(uint32_t now) {
  gpio_set_level((gpio_num_t)PIN_TRIP, 1);
  tripPinAt   = now;
  tripPinHigh = true;
}

void sampleOnce() {
  const uint32_t now = millis();
  // I_send and I_recv read back to back keeps their skew small (CAP-M2-16).
  const int32_t s = (int32_t)analogReadMilliVolts(PIN_I_SEND);
  const int32_t r = (int32_t)analogReadMilliVolts(PIN_I_RECV);
  const int32_t v = (int32_t)analogReadMilliVolts(PIN_V_RECV);
  const int32_t d = s - ((r * CT2_MATCH_Q15) >> 15);   // raw, for the fault record

  if (warm < N) {
    // First cycle after boot: seed each bias with the mean of one cycle.
    seedS += s;
    seedR += r;
    seedV += v;
    if (warm == N - 1) {
      biasS = (int32_t)(((int64_t)seedS << 16) / N);
      biasR = (int32_t)(((int64_t)seedR << 16) / N);
      biasV = (int32_t)(((int64_t)seedV << 16) / N);
    }
  } else {
    const int32_t ys = debias(biasS, s);
    const int32_t yr = debias(biasR, r);
    const int32_t yv = debias(biasV, v);
    pushWindow(wS, phase, ys);
    pushWindow(wR, phase, yr);
    pushWindow(wD, phase, ys - (int32_t)(((int64_t)yr * CT2_MATCH_Q15) >> 15));
    pushWindow(wV, phase, yv);
  }
  if (warm < WARM_SAMPLES) warm++;

  Meas m;
  m.iSend    = rmsMv(wS) * K_I_SEND;
  m.iRecv    = rmsMv(wR) * K_I_RECV;
  m.iDiff    = rmsMv(wD) * K_I_SEND;
  m.vRecv    = rmsMv(wV) * K_V_RECV;
  m.demandVA = m.vRecv * m.iRecv;

  if (recActive) {
    uint16_t k = recCount;
    recBuf[k][0] = (int16_t)s;
    recBuf[k][1] = (int16_t)r;
    recBuf[k][2] = (int16_t)d;
    recBuf[k][3] = (int16_t)v;
    if (++k >= RECORD_SAMPLES) {
      recActive   = false;
      recComplete = true;
    }
    recCount = k;
  }

  if (warm >= WARM_SAMPLES) {
    if (protMode == PROT_ARMED) {
      uint8_t el = TRIP_NONE;
      if (m.iDiff > PICKUP_87_A) {
        el = TRIP_87;
      } else if (m.iSend > PICKUP_50_A && (int32_t)(now - block50Until) >= 0) {
        el = TRIP_50;
      } else if (m.vRecv < PICKUP_27_V && m.iSend < PICKUP_27_I_A) {
        el = TRIP_27;
      }
      if (el != TRIP_NONE) {
        setSwitch(SW_S1, false);
        setSwitch(SW_S2, false);
        raiseTripLine(now);
        protMode = PROT_OFF;
        latchTrip(el, false, now, m);
      }
    } else if (protMode == PROT_TEST) {
      // S1 closed, S2 open. 87 is live on every sample; the 27 test reads
      // the window once it holds only post-closure samples.
      if (testSamples < 0xFFFF) testSamples = (uint16_t)(testSamples + 1);
      uint8_t el = TRIP_NONE;
      if (m.iDiff > PICKUP_87_A) {
        el = TRIP_87;
      } else if (testResult == TEST_RUNNING && testSamples >= TEST_SAMPLES) {
        if (m.vRecv < PICKUP_27_V) el = TRIP_27;
        else testResult = TEST_PASSED;
      }
      if (el != TRIP_NONE) {
        setSwitch(SW_S1, false);
        raiseTripLine(now);
        protMode   = PROT_OFF;
        testResult = TEST_FAILED;
        latchTrip(el, true, now, m);
      }
    } else if (protMode == PROT_SECTION) {
      // Power-up: S1 closed, S2 open, waiting for the bus. 87 only: a dead
      // bus reads like an open conductor, so the 27 waits for S2.
      if (m.iDiff > PICKUP_87_A) {
        setSwitch(SW_S1, false);
        raiseTripLine(now);
        protMode = PROT_OFF;
        latchTrip(TRIP_87, true, now, m);
      }
    }
  }

  if (++phase >= N) {
    phase = 0;
    demandHist[1] = demandHist[0];
    demandHist[0] = m.demandVA;
  }

  portENTER_CRITICAL(&mux);
  measNow = m;
  portEXIT_CRITICAL(&mux);
}

void ARDUINO_ISR_ATTR onSampleTimer() {
  BaseType_t woke = pdFALSE;
  vTaskNotifyGiveFromISR(samplerHandle, &woke);
  if (woke) portYIELD_FROM_ISR();
}

// Checks in with the watchdog once per cycle. If the timer or this task
// stops, the chip restarts and every coil drops.
void samplerTask(void *) {
  esp_task_wdt_add(nullptr);
  for (;;) {
    uint32_t n = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    if (n > 1) overruns = overruns + (n - 1);
    sampleOnce();
    if (phase == 0) esp_task_wdt_reset();
  }
}

// The sampler has seeded its bias and filled one window.
bool sensingSettled() {
  portENTER_CRITICAL(&mux);
  bool ok = warm >= WARM_SAMPLES;
  portEXIT_CRITICAL(&mux);
  return ok;
}

// Arms protection, with the 50 blocked for inrush when asked, unless the
// sampler has tripped since it was put in `from`. The sampler runs on the
// other core, so the check and the change happen together. A trip that
// slips in between is caught by onTrip, which opens S1 and S2 again.
bool armFrom(uint8_t from, uint32_t now, bool blockInrush) {
  portENTER_CRITICAL(&mux);
  bool ok = protMode == from && !tripEv.pending;
  if (ok) {
    if (blockInrush) block50Until = now + INRUSH_BLOCK_MS;
    protMode = PROT_ARMED;
  }
  portEXIT_CRITICAL(&mux);
  return ok;
}

// ======================================================================
// CAN (TWAI, 125 kbit/s)
// ======================================================================

bool canSend(uint32_t base, const uint8_t *data, uint8_t len) {
  if (!canOk) return false;
  twai_message_t msg = {};
  msg.identifier       = base | MY_ID;
  msg.data_length_code = len;
  memcpy(msg.data, data, len);
  if (twai_transmit(&msg, 0) != ESP_OK) {
    canTxFail++;
    return false;
  }
  return true;
}

void sendRequest(uint8_t mask) {
  uint16_t s = tenths(sReq);
  uint8_t d[6] = { MY_ID, reqTry, mask, (uint8_t)s, (uint8_t)(s >> 8), evSeq };
  canSend(CAN_REQUEST, d, sizeof(d));
}

void sendReply(uint8_t to, bool yes, uint16_t spare10, uint8_t why, uint8_t event, uint8_t k) {
  uint8_t d[8] = { MY_ID, to, (uint8_t)(yes ? 1 : 0), (uint8_t)spare10, (uint8_t)(spare10 >> 8),
                   why, event, k };
  canSend(CAN_REPLY, d, sizeof(d));
}

void sendTieClose(uint8_t donorId) {
  uint8_t d[3] = { MY_ID, donorId, evSeq };
  canSend(CAN_TIE_CLOSE, d, sizeof(d));
}

void sendTieClosed(uint8_t requester, bool ok, float v, uint8_t event) {
  uint16_t v10 = tenths(v);
  uint8_t d[6] = { MY_ID, requester, (uint8_t)(ok ? 1 : 0), (uint8_t)v10, (uint8_t)(v10 >> 8), event };
  canSend(CAN_TIE_CLOSED, d, sizeof(d));
}

void sendTieOpen(uint8_t other, uint8_t why) {
  uint8_t d[3] = { MY_ID, other, why };
  canSend(CAN_TIE_OPEN, d, sizeof(d));
}

// ---- neighbor (donor) side, Figure F.M2.8 ----

void onRequest(uint8_t src, const uint8_t *d, uint8_t len, uint32_t now) {
  if (len < 6) return;
  int8_t slot = neighborSlot(src);
  if (slot < 0) return;                         // not one of my two ring neighbors: ignore
  uint8_t k = d[1], mask = d[2], event = d[5];

  // A repeat addressed to my other neighbor still extends my offer: the
  // requester is still deciding (see README, Table F.M2.16 wait).
  if (donor == D_OFFERED && donorFor == slot && donorEvent == event) {
    offerUntil = now + OFFER_HOLD_MS;
  }
  if (!(mask & (1u << MY_ID))) return;          // not addressed to me

  if (donor == D_OFFERED && donorFor == slot && donorEvent == event) {
    sendReply(src, true, offeredSpare10, 0, event, k);   // a repeat gets the same answer
    Serial.printf("CAN request k=%u from SY-%c: same answer, YES spare=%.1f VA\n",
                  (unsigned)k, SY_LETTER[src], offeredSpare10 / 10.0f);
    return;
  }

  uint8_t why = 0;
  if (booting())                                  why = NO_NOT_ENERGIZED;
  else if (zone == Z_LOCKOUT)                     why = NO_LOCKED_OUT;
  else if (zone != Z_NORMAL)                      why = NO_TRIPPED;
  else if (donor == D_STOPPED)                    why = NO_STOPPED;
  else if (donor != D_IDLE)                       why = NO_BUSY;

  uint16_t spare10 = 0;
  if (why == 0) {
    spare10 = tenths(FEEDER_RATING_VA - readMeas().demandVA);
    if (spare10 == 0) why = NO_NO_SPARE;
  }
  if (why != 0) {
    sendReply(src, false, 0, why, event, k);
    Serial.printf("CAN request k=%u from SY-%c: NO, reason %u\n", (unsigned)k, SY_LETTER[src], (unsigned)why);
    return;
  }
  donorFor       = slot;
  donorEvent     = event;
  offeredSpare10 = spare10;
  offerUntil     = now + OFFER_HOLD_MS;
  enterDonor(D_OFFERED, now);
  sendReply(src, true, spare10, 0, event, k);
  Serial.printf("CAN request k=%u from SY-%c: YES spare=%.1f VA\n", (unsigned)k, SY_LETTER[src],
                spare10 / 10.0f);
}

void onTieClose(uint8_t src, const uint8_t *d, uint8_t len, uint32_t now) {
  if (len < 3 || d[1] != MY_ID) return;
  int8_t slot = neighborSlot(src);
  if (donor != D_OFFERED || slot != donorFor || d[2] != donorEvent) {
    Serial.printf("CAN tie-close from SY-%c ignored: no open offer\n", SY_LETTER[src]);
    return;
  }
  block50Until = now + INRUSH_BLOCK_MS;          // the requester's transformer inrush
  setSwitch(NB[slot].tie, true);
  donorAuxAt = 0;
  enterDonor(D_CLOSING, now);
  Serial.printf("DONOR closing %s to SY-%c, 50 blocked %lu ms\n", SW[NB[slot].tie].name,
                SY_LETTER[src], (unsigned long)INRUSH_BLOCK_MS);
}

// ---- requester side, Figures F.M2.7 and F.M2.9 ----

void onReply(uint8_t src, const uint8_t *d, uint8_t len) {
  if (len < 8 || d[1] != MY_ID) return;
  int8_t slot = neighborSlot(src);
  if (slot < 0 || zone != Z_REQUESTING || d[6] != evSeq) return;
  ReplyInfo &rp = reply[slot];
  rp.heard = true;
  rp.yes   = d[2] != 0;
  rp.spare = get16(d + 3) / 10.0f;
  rp.why   = d[5];
  if (rp.yes) Serial.printf("REPLY SY-%c YES spare=%.1f VA\n", SY_LETTER[src], rp.spare);
  else        Serial.printf("REPLY SY-%c NO reason %u\n", SY_LETTER[src], (unsigned)rp.why);
}

void restorationFailed(uint32_t now, const char *why) {
  if (zoneTie >= 0) {
    setSwitch(NB[zoneTie].tie, false);
    sendTieOpen(NB[zoneTie].id, WHY_RESTORE_FAILED);
  }
  zoneTie      = -1;
  farEndClosed = false;
  Serial.printf("RESTORATION failed: %s\n", why);
  block(RC08_RESTORE_FAILED, now);
}

void onTieClosed(uint8_t src, const uint8_t *d, uint8_t len, uint32_t now) {
  if (len < 6 || d[1] != MY_ID || zone != Z_WAIT_DONOR) return;
  if (donorSlot < 0 || src != NB[donorSlot].id || d[5] != evSeq) return;
  float v = get16(d + 3) / 10.0f;
  if (!d[2]) {
    restorationFailed(now, "donor could not confirm its tie end and bus");
    return;
  }
  restoreMs      = now - tIsolated;
  restoreDonorSy = (uint8_t)(src + 1);
  reason         = RC11_RESTORED;
  farEndClosed   = true;
  Serial.printf("RESTORED donor=SY-%c bus=%.1f V restoration_ms=%lu (isolation to tie closed)\n",
                SY_LETTER[src], v, (unsigned long)restoreMs);
  enterZone(Z_ON_TIE, now);
}

void onTieOpen(uint8_t src, const uint8_t *d, uint8_t len, uint32_t now) {
  if (len < 3 || d[1] != MY_ID) return;
  int8_t slot = neighborSlot(src);
  if (slot < 0) return;
  // As donor: the requester has returned to normal or given up.
  if ((donor == D_FEEDING || donor == D_CLOSING) && slot == donorFor) {
    setSwitch(NB[slot].tie, false);
    enterDonor(D_OPENING, now);
    Serial.printf("DONOR tie-open from SY-%c (why %u): opening %s\n", SY_LETTER[src], (unsigned)d[2],
                  SW[NB[slot].tie].name);
  }
  // As requester on a tie: the donor has opened its end (it tripped).
  if (zone == Z_ON_TIE && slot == zoneTie) {
    restorationFailed(now, "the donor opened its tie end");
  }
}

void serviceCan(uint32_t now) {
  if (!canOk) return;
  twai_message_t msg;
  while (twai_receive(&msg, 0) == ESP_OK) {
    if (msg.extd || msg.rtr) continue;
    uint32_t base = msg.identifier & 0x7F0;
    uint8_t  src  = (uint8_t)(msg.identifier & 0x00F);
    uint8_t  len  = msg.data_length_code;
    if (src > SY_D || src == MY_ID || len < 3 || msg.data[0] != src) continue;
    switch (base) {
      case CAN_REQUEST:    onRequest(src, msg.data, len, now);   break;
      case CAN_REPLY:      onReply(src, msg.data, len);          break;
      case CAN_TIE_CLOSE:  onTieClose(src, msg.data, len, now);  break;
      case CAN_TIE_CLOSED: onTieClosed(src, msg.data, len, now); break;
      case CAN_TIE_OPEN:   onTieOpen(src, msg.data, len, now);   break;
      default: break;
    }
  }

  // Bus health: recover from bus-off, report state changes. Protection
  // does not depend on any of this.
  if (now - lastCanCheck >= 200) {
    lastCanCheck = now;
    twai_status_info_t st;
    if (twai_get_status_info(&st) == ESP_OK) {
      if (st.state != lastCanState) {
        Serial.printf("CAN state %d (tx_err=%lu rx_err=%lu)\n", (int)st.state,
                      (unsigned long)st.tx_error_counter, (unsigned long)st.rx_error_counter);
        lastCanState = st.state;
      }
      if (st.state == TWAI_STATE_BUS_OFF) twai_initiate_recovery();
      else if (st.state == TWAI_STATE_STOPPED) twai_start();
    }
  }
}

// ======================================================================
// Zone state machine (Figures F.M2.6, F.M2.7, F.M2.10)
// ======================================================================

void enterZone(ZoneState z, uint32_t now) {
  if (zone != z) Serial.printf("ZONE %s -> %s t_ms=%lu\n", ZONE_NAME[zone], ZONE_NAME[z], (unsigned long)now);
  zone      = z;
  zoneSince = now;
}

void enterDonor(DonorState d, uint32_t now) {
  if (donor != d) Serial.printf("DONOR %s -> %s t_ms=%lu\n", DONOR_NAME[donor], DONOR_NAME[d], (unsigned long)now);
  donor      = d;
  donorSince = now;
}

void block(uint8_t rc, uint32_t now) {
  reason = rc;
  Serial.printf("BLOCKED %s\n", RC_TEXT[rc]);
  enterZone(Z_BLOCKED, now);
}

void enterNormal(uint32_t now) {
  tripEvt        = TRIP_NONE;
  faultType      = FT_NONE;
  reason         = RC12_NORMAL;
  restoreDonorSy = 0;
  restoreMs      = 0;
  farEndClosed   = false;
  alarms        &= (donor == D_STOPPED) ? ALM_SWITCH_FAIL : 0;
  normalSince    = now;
  Serial.printf("NORMAL radial, ties open\n");
  enterZone(Z_NORMAL, now);
}

// Switch failure during return to normal: the section is isolated again
// (the load keeps whatever tie it has) and the zone stops for an operator.
void switchFailure(uint32_t now) {
  setProtMode(PROT_OFF);
  setSwitch(SW_S1, false);
  setSwitch(SW_S2, false);
  alarms |= ALM_SWITCH_FAIL;
  reason  = RC09_SWITCH_FAIL;
  Serial.printf("ALARM switch failure: S1 %s/%s, S2 %s/%s, T_AB %s/%s, T_AD %s/%s (commanded/aux)\n",
                swCmdClosed[0] ? "closed" : "open", aux[0].closed ? "closed" : "open",
                swCmdClosed[1] ? "closed" : "open", aux[1].closed ? "closed" : "open",
                swCmdClosed[2] ? "closed" : "open", aux[2].closed ? "closed" : "open",
                swCmdClosed[3] ? "closed" : "open", aux[3].closed ? "closed" : "open");
  enterZone(Z_STOPPED, now);
}

const char *elementName(uint8_t e) {
  switch (e) {
    case TRIP_87: return "87";
    case TRIP_50: return "50";
    case TRIP_27: return "27";
    default:      return "none";
  }
}

void onTrip(const TripEvent &ev, uint32_t now) {
  // The sampler has opened the section already. Opening both again covers
  // an S2 close that loop() commanded in the same instant (see armFrom).
  setSwitch(SW_S1, false);
  setSwitch(SW_S2, false);

  tTrip       = ev.tMs;
  tripWasTest = ev.test;
  tripElement = ev.element;
  tripEvt     = (uint8_t)(ev.element | (ev.test ? TRIP_EVT_TEST_FLAG : 0));

  // FAULT_TYPE from the element that picked up. A short that picks up again
  // while the zone already has a pickup counted is reported as intermittent.
  if (ev.element == TRIP_87)      faultType = (!ev.test && pickups >= 1) ? FT_INTERMITTENT : FT_SHORT;
  else if (ev.element == TRIP_27) faultType = FT_OPEN;
  else                            faultType = FT_OVERLOAD;   // 50: past CT2 (transformer, load area)

  if (!ev.test && zoneTie < 0) sReq = ev.sReq;
  if (pickups < 255) pickups++;
  tripHeld  = true;
  saveDirty = true;

  const char *how = !ev.test ? "" : booting() ? " (power-up close)" : " (return-to-normal test)";
  Serial.printf("TRIP %s%s I_diff=%.3f A I_send=%.3f A I_recv=%.3f A V_recv=%.2f V t_ms=%lu pickups=%u\n",
                elementName(ev.element), how, ev.iDiff, ev.iSend,
                ev.iRecv, ev.vRecv, (unsigned long)ev.tMs, (unsigned)pickups);
  if (donor != D_IDLE && donor != D_STOPPED) abortDonor(now, WHY_DONOR_TRIPPED);
  enterZone(Z_ISOLATING, now);
}

void startRestoration(uint32_t now) {
  evSeq++;
  reqTry = 1;
  for (int k = 0; k < 2; k++) reply[k] = ReplyInfo{ false, false, 0.0f, 0 };
  alarms &= (uint8_t)~(ALM_NO_REPLY[0] | ALM_NO_REPLY[1]);
  donorSlot   = -1;
  windowStart = now;
  sendRequest(BOTH_NEIGHBORS);
  Serial.printf("REQUEST k=1 to SY-%c and SY-%c, S_req=%.2f VA (pre-fault demand)\n",
                SY_LETTER[NB[0].id], SY_LETTER[NB[1].id], sReq);
  enterZone(Z_REQUESTING, now);
}

void decide(uint32_t now) {
  int8_t best = -1;
  for (int8_t k = 0; k < 2; k++) {
    const ReplyInfo &rp = reply[k];
    if (rp.heard && rp.yes && rp.spare >= sReq && (best < 0 || rp.spare > reply[best].spare)) best = k;
  }
  if (best < 0) {
    block((reply[0].heard || reply[1].heard) ? RC05_NO_CAPACITY : RC04_NO_REPLY, now);
    return;
  }
  // Own bus dead: S1, S2 and both tie ends open.
  for (uint8_t i = 0; i < NUM_SW; i++) {
    if (auxClosed(i)) {
      block(RC06_PARALLEL, now);
      return;
    }
  }
  donorSlot = best;
  zoneTie   = best;
  setSwitch(NB[best].tie, true);
  Serial.printf("DECIDE donor SY-%c (spare %.1f VA >= %.2f VA): closing %s\n", SY_LETTER[NB[best].id],
                reply[best].spare, sReq, SW[NB[best].tie].name);
  enterZone(Z_CLOSING_TIE, now);
}

void startReturnToNormal(uint32_t now) {
  // The operator has reset the trip: save that before anything closes, so a
  // restart from here on closes through the power-up sequence.
  tripHeld = false;
  saveState();
  Serial.printf("RETURN TO NORMAL: closing S1, S2 stays open%s\n",
                zoneTie >= 0 ? ", load stays on the tie" : "");
  rtnS2Closed = false;
  setSwitch(SW_S1, true);
  enterZone(Z_RTN_CLOSE_S1, now);
}

void serviceZone(uint32_t now) {
  const uint32_t inState = now - zoneSince;

  switch (zone) {
    case Z_BOOT:
      // Every coil off. Once the sampler has settled, close from the source
      // end: S1 first, S2 once the section is energized.
      if (sensingSettled()) {
        if (!allSwitchesMatch()) {
          alarms |= ALM_SWITCH_FAIL;
          reason  = RC09_SWITCH_FAIL;
          Serial.printf("ALARM switch failure at power-up: an aux contact reads closed with every coil off\n");
          enterZone(Z_STOPPED, now);
          break;
        }
        setSwitch(SW_S1, true);
        Serial.printf("POWER-UP closing S1, S2 stays open\n");
        enterZone(Z_BOOT_CLOSE_S1, now);
      }
      break;

    case Z_BOOT_CLOSE_S1:
      if (auxClosed(SW_S1)) {
        setProtMode(PROT_SECTION);
        vOk = false;
        Serial.printf("POWER-UP S1 closed: 87 live, waiting for V_recv >= %.1f V\n", ARM_V);
        enterZone(Z_WAIT_BUS, now);
      } else if (inState >= SWITCH_CONFIRM_MS) {
        switchFailure(now);
      }
      break;

    case Z_WAIT_BUS: {
      // Arm protection once the section is energized (Figure F.M2.6), then
      // close S2 the way a return to normal does.
      bool ok = readMeas().vRecv >= ARM_V;
      if (ok && !vOk) vOkSince = now;
      vOk = ok;
      if (ok && (now - vOkSince) >= ARM_HOLD_MS && armFrom(PROT_SECTION, now, true)) {
        setSwitch(SW_S2, true);
        Serial.printf("ARMED: section energized, V_recv=%.2f V; closing S2, 50 blocked %lu ms\n",
                      readMeas().vRecv, (unsigned long)INRUSH_BLOCK_MS);
        enterZone(Z_RTN_CHECK, now);   // every switch checked against its command, then normal
      }
      break;
    }

    case Z_NORMAL:
      if (pickups > 0 && (now - normalSince) >= LOCKOUT_CLEAR_MS) {
        pickups = 0;
        Serial.printf("86 count cleared: 60 s back in normal\n");
      }
      break;

    case Z_ISOLATING: {
      bool s1Open = !auxClosed(SW_S1), s2Open = !auxClosed(SW_S2);
      if (s1Open && s2Open) {
        tIsolated = now;
        Serial.printf("ISOLATED S1 and S2 open %lu ms after the trip\n", (unsigned long)(now - tTrip));
        if (pickups >= LOCKOUT_PICKUPS) {
          alarms |= ALM_86;
          reason  = RC02_LOCKOUT;
          Serial.printf("LOCKOUT 86: %u pickups in this zone; press the lockout reset\n", (unsigned)pickups);
          enterZone(Z_LOCKOUT, now);
          saveDirty = true;
        } else if (zoneTie >= 0) {
          Serial.printf("FAULT still present: load stays on the tie\n");
          enterZone(Z_ON_TIE, now);
        } else if (tripWasTest) {
          Serial.printf("FAULT still present: section stays isolated\n");
          enterZone(Z_BLOCKED, now);
        } else if (tripElement == TRIP_87 || tripElement == TRIP_27) {
          startRestoration(now);                 // connector A
        } else {
          block(RC03_PAST_CT2, now);             // 50 only: a tie would feed the fault
        }
      } else if (inState >= SWITCH_CONFIRM_MS) {
        alarms |= ALM_FAIL_LED;
        reason  = RC01_NOT_ISOLATED;
        Serial.printf("FAIL TO ISOLATE: S1 %s, S2 %s after %lu ms\n", s1Open ? "open" : "CLOSED",
                      s2Open ? "open" : "CLOSED", (unsigned long)SWITCH_CONFIRM_MS);
        enterZone(Z_FAIL_ISOLATE, now);
      }
      break;
    }

    case Z_REQUESTING:
      if ((now - windowStart) >= REPLY_WINDOW_MS) {
        uint8_t silent = 0;
        for (int k = 0; k < 2; k++) {
          if (!reply[k].heard) silent |= (uint8_t)(1u << NB[k].id);
        }
        if (silent == 0) {
          decide(now);
        } else if (reqTry < REQUEST_TRIES) {
          reqTry++;
          windowStart = now;
          sendRequest(silent);
          Serial.printf("REQUEST k=%u repeated to the silent neighbor(s)\n", (unsigned)reqTry);
        } else {
          for (int k = 0; k < 2; k++) {
            if (!reply[k].heard) {
              alarms |= ALM_NO_REPLY[k];
              Serial.printf("ALARM no reply from SY-%c after %u requests\n", SY_LETTER[NB[k].id],
                            (unsigned)REQUEST_TRIES);
            }
          }
          decide(now);
        }
      }
      break;

    case Z_CLOSING_TIE:
      if (auxClosed(NB[zoneTie].tie)) {
        sendTieClose(NB[donorSlot].id);
        Serial.printf("TIE %s closed: tie-close sent to SY-%c\n", SW[NB[zoneTie].tie].name,
                      SY_LETTER[NB[donorSlot].id]);
        enterZone(Z_WAIT_DONOR, now);
      } else if (inState >= SWITCH_CONFIRM_MS) {
        setSwitch(NB[zoneTie].tie, false);
        zoneTie = -1;
        alarms |= ALM_TIE_RELAY;
        Serial.printf("ALARM tie relay: own tie end did not close\n");
        block(RC07_OWN_TIE, now);
      }
      break;

    case Z_WAIT_DONOR:
      if (inState >= DONOR_WAIT_MS) restorationFailed(now, "donor not confirmed within 200 ms");
      break;

    case Z_RTN_CLOSE_S1:
      if (auxClosed(SW_S1)) {
        portENTER_CRITICAL(&mux);
        testSamples = 0;
        testResult  = TEST_RUNNING;
        protMode    = PROT_TEST;
        portEXIT_CRITICAL(&mux);
        Serial.printf("RTN test: S1 closed, reading one cycle at both ends\n");
        enterZone(Z_RTN_TEST, now);
      } else if (inState >= SWITCH_CONFIRM_MS) {
        switchFailure(now);
      }
      break;

    case Z_RTN_TEST: {
      uint8_t result = testResult;
      if (result == TEST_PASSED) {
        // The 87 stays live after the test passes, so arm only if it has not
        // tripped since. If it has, the trip event is handled next pass.
        const bool onTie = zoneTie >= 0;
        if (armFrom(PROT_TEST, now, !onTie)) {   // 50 inrush block only for a cold close
          Serial.printf("RTN test passed: no pickup\n");
          setSwitch(SW_S2, true);
          if (onTie) {
            Serial.printf("RTN closing S2: both paths in parallel for %lu ms\n", (unsigned long)PARALLEL_MS);
            enterZone(Z_RTN_PARALLEL, now);
          } else {
            Serial.printf("RTN closing S2, 50 blocked %lu ms\n", (unsigned long)INRUSH_BLOCK_MS);
            enterZone(Z_RTN_CHECK, now);
          }
        }
      } else if (result == TEST_RUNNING && inState >= SWITCH_CONFIRM_MS) {
        // The sampler should answer within 25 ms; treat silence as a failed test.
        setProtMode(PROT_OFF);
        setSwitch(SW_S1, false);
        Serial.printf("RTN test gave no result: S1 opened\n");
        tTrip = now;
        tripWasTest = true;
        enterZone(Z_ISOLATING, now);
      }
      // TEST_FAILED arrives as a trip event (onTrip).
      break;
    }

    case Z_RTN_PARALLEL:
      if (!rtnS2Closed) {
        if (auxClosed(SW_S2)) {
          rtnS2Closed = true;
          rtnS2At     = now;
        } else if (inState >= SWITCH_CONFIRM_MS) {
          switchFailure(now);
        }
      } else if ((now - rtnS2At) >= PARALLEL_MS) {
        setSwitch(NB[zoneTie].tie, false);
        sendTieOpen(NB[zoneTie].id, WHY_RETURN_TO_NORMAL);
        Serial.printf("RTN parallel done: opening %s, tie-open sent to SY-%c\n", SW[NB[zoneTie].tie].name,
                      SY_LETTER[NB[zoneTie].id]);
        zoneTie      = -1;
        farEndClosed = false;
        enterZone(Z_RTN_CHECK, now);
      }
      break;

    case Z_RTN_CHECK:
      if (allSwitchesMatch()) {
        enterNormal(now);                        // connector C: detection re-armed
      } else if (inState >= SWITCH_CONFIRM_MS) {
        switchFailure(now);
      }
      break;

    default:
      break;   // Z_FAIL_ISOLATE, Z_ON_TIE, Z_BLOCKED, Z_LOCKOUT, Z_STOPPED wait for an operator
  }
}

// ======================================================================
// Donor role (Figure F.M2.8)
// ======================================================================

// Own zone tripped, or the role has to end early: open the donor tie end.
void abortDonor(uint32_t now, uint8_t why) {
  if (donorFor < 0) {
    enterDonor(D_IDLE, now);
    return;
  }
  if (donor == D_CLOSING || donor == D_FEEDING) {
    setSwitch(NB[donorFor].tie, false);
    sendTieOpen(NB[donorFor].id, why);
    Serial.printf("DONOR role ended: opening %s, tie-open sent to SY-%c\n", SW[NB[donorFor].tie].name,
                  SY_LETTER[NB[donorFor].id]);
    enterDonor(D_OPENING, now);
  } else if (donor == D_OFFERED) {
    donorFor = -1;
    enterDonor(D_IDLE, now);
  }
}

void serviceDonor(uint32_t now) {
  const uint32_t inState = now - donorSince;
  switch (donor) {
    case D_OFFERED:
      if ((int32_t)(now - offerUntil) >= 0) {
        Serial.printf("DONOR not selected by SY-%c: no action\n", SY_LETTER[NB[donorFor].id]);
        donorFor = -1;
        enterDonor(D_IDLE, now);
      }
      break;

    case D_CLOSING: {
      uint8_t tie = NB[donorFor].tie;
      if (auxClosed(tie) && donorAuxAt == 0) donorAuxAt = now;
      // One full cycle after the aux contact closes, the V_recv window
      // reflects the bus with both loads on it.
      if (donorAuxAt != 0 && (now - donorAuxAt) >= 20) {
        float v = readMeas().vRecv;
        if (v >= BUS_OK_MIN_V && v <= BUS_OK_MAX_V) {
          sendTieClosed(NB[donorFor].id, true, v, donorEvent);
          reason = RC10_DONOR;
          Serial.printf("DONOR feeding SY-%c through %s, bus %.2f V\n", SY_LETTER[NB[donorFor].id],
                        SW[tie].name, v);
          enterDonor(D_FEEDING, now);
          break;
        }
      }
      if (inState >= DONOR_CONFIRM_MS) {
        float v = readMeas().vRecv;
        setSwitch(tie, false);
        sendTieClosed(NB[donorFor].id, false, v, donorEvent);
        alarms |= ALM_SWITCH_FAIL;
        reason  = RC13_STOPPED;
        Serial.printf("ALARM donor: %s aux %s, bus %.2f V: tie end opened, operator check\n", SW[tie].name,
                      auxClosed(tie) ? "closed" : "OPEN", v);
        enterDonor(D_STOPPED, now);
      }
      break;
    }

    case D_OPENING:
      if (!auxClosed(NB[donorFor].tie)) {
        Serial.printf("DONOR %s open: role ended\n", SW[NB[donorFor].tie].name);
        donorFor = -1;
        if (zone == Z_NORMAL) reason = RC12_NORMAL;
        enterDonor(D_IDLE, now);
      } else if (inState >= SWITCH_CONFIRM_MS) {
        alarms |= ALM_SWITCH_FAIL;
        reason  = RC13_STOPPED;
        Serial.printf("ALARM donor: %s did not open, operator check\n", SW[NB[donorFor].tie].name);
        enterDonor(D_STOPPED, now);
      }
      break;

    default:
      break;   // D_IDLE, D_FEEDING (until tie-open), D_STOPPED (until branch reset)
  }
}

// ======================================================================
// Operator inputs
// ======================================================================

bool readButton(const Button &b) { return digitalRead(b.pin) == LOW; }

void initButton(Button &b, uint8_t pin, uint32_t now) {
  b.pin      = pin;
  b.raw      = readButton(b);
  b.pressed  = b.raw;                // a button held at power-up is not a press
  b.rawSince = now;
}

bool pressedEdge(Button &b, uint32_t now) {
  bool r = readButton(b);
  if (r != b.raw) {
    b.raw      = r;
    b.rawSince = now;
  }
  if (b.raw != b.pressed && (now - b.rawSince) >= BUTTON_DEBOUNCE_MS) {
    b.pressed = b.raw;
    return b.pressed;
  }
  return false;
}

void onBranchReset(uint32_t now) {
  Serial.printf("BRANCH RESET pressed in %s\n", ZONE_NAME[zone]);
  if (donor == D_STOPPED) {
    if (switchMatches(SW_TAB) && switchMatches(SW_TAD)) {
      donorFor = -1;
      alarms  &= (uint8_t)~ALM_SWITCH_FAIL;
      Serial.printf("DONOR operator check done: tie ends match their commands\n");
      enterDonor(D_IDLE, now);
    } else {
      Serial.printf("DONOR still stopped: a tie end disagrees with its command\n");
    }
  }
  switch (zone) {
    case Z_LOCKOUT:
      alarms |= ALM_RESET_REFUSED;
      reason  = RC02_LOCKOUT;
      Serial.printf("RESET refused: press the lockout reset first\n");
      break;
    case Z_ON_TIE:
    case Z_BLOCKED:
      startReturnToNormal(now);
      break;
    case Z_FAIL_ISOLATE:
    case Z_STOPPED:
      if (zone == Z_FAIL_ISOLATE ? (!auxClosed(SW_S1) && !auxClosed(SW_S2)) : allSwitchesMatch()) {
        alarms &= (uint8_t)~(ALM_FAIL_LED | ALM_SWITCH_FAIL);
        startReturnToNormal(now);
      } else {
        Serial.printf("RESET refused: switches still disagree with their commands, operator check\n");
      }
      break;
    case Z_NORMAL:
      Serial.printf("RESET: already in normal configuration\n");
      break;
    default:
      Serial.printf("RESET ignored: sequence in progress\n");
      break;
  }
}

void onLockoutReset(uint32_t now) {
  if (zone != Z_LOCKOUT) {
    Serial.printf("86 RESET: no lockout\n");
    return;
  }
  pickups = 0;
  alarms &= (uint8_t)~(ALM_86 | ALM_RESET_REFUSED);
  reason  = RC_NONE;
  Serial.printf("86 RESET: lockout cleared; branch reset returns the branch to normal\n");
  enterZone(zoneTie >= 0 ? Z_ON_TIE : Z_BLOCKED, now);
  saveDirty = true;
}

// ======================================================================
// ICD-4 status link to the Module 4 node
// ======================================================================

uint8_t flisrCode() {
  switch (zone) {
    case Z_BOOT:
    case Z_BOOT_CLOSE_S1:
    case Z_WAIT_BUS:
    case Z_NORMAL:      return (donor == D_CLOSING || donor == D_FEEDING) ? FS_DONOR : FS_NORMAL;
    case Z_REQUESTING:
    case Z_CLOSING_TIE:
    case Z_WAIT_DONOR:  return FS_REQUESTING;
    case Z_ON_TIE:      return FS_RESTORED;
    case Z_LOCKOUT:     return FS_LOCKOUT;
    case Z_BLOCKED:
    case Z_FAIL_ISOLATE:
    case Z_STOPPED:     return FS_BLOCKED;
    default:            return FS_TRIPPED;   // isolating, return-to-normal steps
  }
}

// SW_STATE bits 0 S1 closed, 1 S2 closed, 2 own tie end closed, 3 the far
// (donor) end closed, 4 to 6 fault-injection sense (not available here).
uint16_t swStateBits() {
  uint16_t b = 0;
  if (auxClosed(SW_S1)) b |= 1u << 0;
  if (auxClosed(SW_S2)) b |= 1u << 1;
  if (auxClosed(SW_TAB) || auxClosed(SW_TAD)) b |= 1u << 2;
  if (farEndClosed || donor == D_FEEDING) b |= 1u << 3;
  return b;
}

void serviceStatusLink(uint32_t now) {
  // Fields whose change sends a frame at once and moves T_MS.
  uint8_t sig[12];
  uint16_t sw = swStateBits();
  put16(sig, sw);
  sig[2] = tripEvt;
  sig[3] = faultType;
  sig[4] = flisrCode();
  sig[5] = reason;
  sig[6] = restoreDonorSy;
  put32(sig + 7, restoreMs);
  sig[11] = alarms;
  if (memcmp(sig, lastSig, sizeof(sig)) != 0) {
    memcpy(lastSig, sig, sizeof(sig));
    tChange      = now;
    framePending = true;
  }
  bool due = (now - lastFrameAt) >= FRAME_HEARTBEAT_MS;
  if (!(due || (framePending && (now - lastFrameAt) >= FRAME_MIN_GAP_MS))) return;

  Meas m = readMeas();
  uint8_t f[32];
  put16(f + 0, txSeq++);
  put32(f + 2, tChange);
  put16(f + 6, sw);
  f[8]  = tripEvt;
  f[9]  = faultType;
  f[10] = sig[4];
  putF(f + 11, m.iSend);        // I_BRANCH.1 (CT1)
  putF(f + 15, m.iRecv);        // I_BRANCH.3 (CT2)
  putF(f + 19, NAN);            // I_RESTORE: not measured here
  f[23] = reason;
  f[24] = restoreDonorSy;
  put32(f + 25, restoreMs);
  f[29] = alarms;
  put16(f + 30, crc16(f, 30));
  Serial2.write(f, sizeof(f));
  lastFrameAt  = now;
  framePending = false;
}

// Node to controller, 26 bytes. No sync byte in ICD-4: the parser slides
// one byte at a time until the CRC matches.
void serviceNodeRx(uint32_t now) {
  while (Serial2.available() > 0) {
    nodeBuf[nodeLen++] = (uint8_t)Serial2.read();
    if (nodeLen < sizeof(nodeBuf)) continue;
    if (crc16(nodeBuf, 24) == get16(nodeBuf + 24)) {
      nodeData.seq    = get16(nodeBuf + 0);
      nodeData.tMs    = get32(nodeBuf + 2);
      nodeData.vSub   = getF(nodeBuf + 6);
      nodeData.iSub   = getF(nodeBuf + 10);
      nodeData.pSub   = getF(nodeBuf + 14);
      nodeData.pLoad  = getF(nodeBuf + 18);
      nodeData.health = get16(nodeBuf + 22);
      nodeData.at     = now;
      nodeData.valid  = true;
      nodeLen = 0;
    } else {
      memmove(nodeBuf, nodeBuf + 1, sizeof(nodeBuf) - 1);
      nodeLen = sizeof(nodeBuf) - 1;
    }
  }
}

// ======================================================================
// Panel LEDs and TRIP line
// ======================================================================

void serviceOutputs(uint32_t now) {
  bool tripped = zone != Z_NORMAL && !booting();
  bool normalLed = (zone == Z_NORMAL) || (booting() && ((now / 500) % 2 == 0));
  digitalWrite(PIN_LED_NORMAL, normalLed ? HIGH : LOW);
  digitalWrite(PIN_LED_TRIP, tripped ? HIGH : LOW);
  digitalWrite(PIN_LED_86, zone == Z_LOCKOUT ? HIGH : LOW);
  bool fail = zone == Z_FAIL_ISOLATE || zone == Z_STOPPED || donor == D_STOPPED;
  digitalWrite(PIN_LED_FAIL, fail ? HIGH : LOW);

  if (tripPinHigh && (now - tripPinAt) >= TRIP_PULSE_MS) {
    gpio_set_level((gpio_num_t)PIN_TRIP, 0);
    tripPinHigh = false;
  }
}

// ======================================================================
// USB serial
// ======================================================================

void printStatus() {
  Meas m = readMeas();
  uint32_t now = millis();
  Serial.printf("STATUS SY-%c %s  zone=%s  donor=%s  flisr=%u  reason=%s\n", SY_LETTER[MY_ID], MY_NAME,
                ZONE_NAME[zone], DONOR_NAME[donor], (unsigned)flisrCode(), RC_TEXT[reason]);
  Serial.printf("  I_send=%.3f A  I_recv=%.3f A  I_diff=%.3f A  V_recv=%.2f V  demand=%.2f VA  spare=%.2f VA\n",
                m.iSend, m.iRecv, m.iDiff, m.vRecv, m.demandVA, FEEDER_RATING_VA - m.demandVA);
  Serial.printf("  switches (commanded/aux):");
  for (uint8_t i = 0; i < NUM_SW; i++) {
    Serial.printf("  %s %s/%s", SW[i].name, swCmdClosed[i] ? "closed" : "open", aux[i].closed ? "closed" : "open");
  }
  Serial.printf("\n  protection=%s  pickups=%u  alarms=0x%02X  trip_evt=0x%02X  fault_type=%u  overruns=%lu\n",
                protMode == PROT_ARMED ? "armed" : protMode == PROT_TEST ? "test" :
                protMode == PROT_SECTION ? "87 only (power-up)" : "off", (unsigned)pickups,
                (unsigned)alarms, (unsigned)tripEvt, (unsigned)faultType, (unsigned long)overruns);
  Serial.printf("  CAN %s state=%d tx_fail=%lu  node %s",
                canOk ? "up" : "DOWN", (int)lastCanState, (unsigned long)canTxFail,
                nodeData.valid ? ((now - nodeData.at) > NODE_STALE_MS ? "stale" : "ok") : "not heard");
  if (nodeData.valid) {
    Serial.printf(" V_SUB=%.2f V I_SUB=%.3f A P_SUB=%.2f W P_LOAD=%.2f W", nodeData.vSub, nodeData.iSub,
                  nodeData.pSub, nodeData.pLoad);
  }
  Serial.printf("\n  fault record: %s\n",
                recComplete ? "complete, type d to dump" : recActive ? "recording" : "none");
}

void dumpRecord() {
  if (!recComplete) {
    Serial.printf("RECORD none complete\n");
    return;
  }
  Serial.printf("RECORD zone=SY-%c element=%s trip_t_ms=%lu samples=%u rate=1920\n", SY_LETTER[MY_ID],
                elementName(recElement), (unsigned long)recTripMs, (unsigned)RECORD_SAMPLES);
  Serial.printf("RECORD i,I_send_A,I_recv_A,I_diff_A,V_recv_V\n");
  for (uint16_t i = 0; i < RECORD_SAMPLES; i++) {
    if ((i % 64) == 0) esp_task_wdt_reset();   // the whole dump takes about 30 s at 115200 baud
    Serial.printf("%u,%.4f,%.4f,%.4f,%.3f\n", (unsigned)i,
                  (recBuf[i][0] - recBias[0]) * K_I_SEND, (recBuf[i][1] - recBias[1]) * K_I_RECV,
                  (recBuf[i][2] - recBias[2]) * K_I_SEND, (recBuf[i][3] - recBias[3]) * K_V_RECV);
  }
  Serial.printf("RECORD end\n");
  recComplete = false;   // the next trip starts a new record
}

void handleSerial(uint32_t now) {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    switch (c) {
      case '?':           printStatus(); break;
      case 'b': case 'B': onBranchReset(now); break;
      case 'l': case 'L': onLockoutReset(now); break;
      case 'd': case 'D': dumpRecord(); break;
      default: break;
    }
  }
}

// ======================================================================
// Setup and loop
// ======================================================================

const char *resetReasonText(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:  return "power-on";
    case ESP_RST_EXT:      return "external reset";
    case ESP_RST_SW:       return "software restart";
    case ESP_RST_PANIC:    return "crash (panic)";
    case ESP_RST_INT_WDT:  return "interrupt watchdog";
    case ESP_RST_TASK_WDT: return "task watchdog";
    case ESP_RST_WDT:      return "other watchdog";
    case ESP_RST_BROWNOUT: return "brownout: check the relay supply";
    default:               return "other";
  }
}

void setup() {
  // Coils off first: every switch open (all four are NO). The level is set
  // before the pin becomes an output so it never drives a coil on.
  for (uint8_t i = 0; i < NUM_SW; i++) {
    const uint32_t off = RELAY_ACTIVE_HIGH ? 0 : 1;
    gpio_set_level((gpio_num_t)SW[i].drivePin, off);
    pinMode(SW[i].drivePin, OUTPUT);
    gpio_set_level((gpio_num_t)SW[i].drivePin, off);
    swCmdClosed[i] = SW[i].normallyClosed;   // false: commanded open
  }
  pinMode(PIN_TRIP, OUTPUT);
  gpio_set_level((gpio_num_t)PIN_TRIP, 0);
  const uint8_t leds[4] = { PIN_LED_NORMAL, PIN_LED_TRIP, PIN_LED_86, PIN_LED_FAIL };
  for (uint8_t i = 0; i < 4; i++) {
    pinMode(leds[i], OUTPUT);
    digitalWrite(leds[i], LOW);
  }

  Serial.begin(SERIAL_BAUD);
  Serial2.begin(LINK_BAUD, SERIAL_8N1, PIN_M4_RX, PIN_M4_TX);

  for (uint8_t i = 0; i < NUM_SW; i++) pinMode(SW[i].auxPin, INPUT_PULLUP);
  pinMode(PIN_BR_RESET, INPUT_PULLUP);
  pinMode(PIN_RESET_86, INPUT);              // external 10 k pull-up
  delay(10);

  uint32_t now = millis();
  for (uint8_t i = 0; i < NUM_SW; i++) {
    bool c = digitalRead(SW[i].auxPin) == LOW;
    aux[i] = AuxInput{ c, c, false, now, now };
  }
  initButton(btnBranch, PIN_BR_RESET, now);
  initButton(btn86, PIN_RESET_86, now);

  // ADC1 at 11 dB: 150 to 2450 mV (Table F.M2.13). The first reads set up
  // the channels, so do them before the timer starts.
  analogReadResolution(12);
  const uint8_t adcPins[3] = { PIN_I_SEND, PIN_I_RECV, PIN_V_RECV };
  for (uint8_t i = 0; i < 3; i++) {
    analogSetPinAttenuation(adcPins[i], ADC_11db);
    (void)analogReadMilliVolts(adcPins[i]);
  }

  // CAN
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)PIN_CAN_TX, (gpio_num_t)PIN_CAN_RX,
                                                        TWAI_MODE_NORMAL);
  g.tx_queue_len = 8;
  g.rx_queue_len = 16;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_125KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  canOk = twai_driver_install(&g, &t, &f) == ESP_OK && twai_start() == ESP_OK;

  delay(200);   // gives the serial monitor time to attach after a reset
  Serial.printf("\nSGTB M2 switchyard controller, SY-%c %s, Rev 1\n", SY_LETTER[MY_ID], MY_NAME);
  Serial.printf("Restart  %s\n", resetReasonText(esp_reset_reason()));
  Serial.printf("Sensing  I_send 36  I_recv 39  V_recv 34 (ADC1, 1920 samples/s)\n");
  Serial.printf("Relays   S1 16  S2 17  T_AB 18  T_AD 19 (all NO: high = coil on = closed)   aux 25 26 27 14\n");
  Serial.printf("Panel    NORMAL 32  TRIP 33  86 23  FAIL 13  BR_RESET 4  RESET_86 35\n");
  Serial.printf("CAN      TX 21  RX 22  125 kbit/s %s   Node UART TX 5 RX 15  TRIP 2\n", canOk ? "up" : "FAILED");
  Serial.printf("Settings 87 > %.2f A  50 > %.2f A  27 < %.1f V with I_send < %.3f A\n", PICKUP_87_A,
                PICKUP_50_A, PICKUP_27_V, PICKUP_27_I_A);
  Serial.printf("Keys: ? status, b branch reset, l 86 reset, d dump fault record\n");

  restoreState();   // may hold the section open: BLOCKED, LOCKOUT_86 or STOPPED
  if (zone == Z_BOOT) {
    Serial.printf("POWER-UP every switch open. S1 closes once the sampler settles, S2 once V_recv >= %.1f V "
                  "for %lu ms\n", ARM_V, (unsigned long)ARM_HOLD_MS);
  }

  // Watchdog: the core starts it at 5 s on core 0's idle task. Tighten it;
  // the sampler subscribes itself and loop() is added below.
  esp_task_wdt_config_t wdt = {};
  wdt.timeout_ms     = WDT_TIMEOUT_MS;
  wdt.idle_core_mask = 1u << 0;
  wdt.trigger_panic  = true;
  if (esp_task_wdt_reconfigure(&wdt) != ESP_OK) esp_task_wdt_init(&wdt);

  // Sampler on core 0, above everything the Arduino loop does on core 1.
  xTaskCreatePinnedToCore(samplerTask, "sampler", 4096, nullptr, configMAX_PRIORITIES - 2, &samplerHandle, 0);
  sampleTimer = timerBegin(TIMER_HZ);
  timerAttachInterrupt(sampleTimer, &onSampleTimer);
  timerAlarm(sampleTimer, TIMER_TICKS, true, 0);

  zoneSince  = millis();
  donorSince = zoneSince;
  enableLoopWDT();   // the Arduino core checks in after every pass of loop()
}

void loop() {
  uint32_t now = millis();

  serviceAux(now);

  TripEvent ev;
  portENTER_CRITICAL(&mux);
  ev = tripEv;
  tripEv.pending = false;
  portEXIT_CRITICAL(&mux);
  if (ev.pending) onTrip(ev, now);

  if (pressedEdge(btn86, now))     onLockoutReset(now);
  if (pressedEdge(btnBranch, now)) onBranchReset(now);
  handleSerial(now);

  serviceCan(now);
  serviceZone(now);
  serviceDonor(now);
  serviceNodeRx(now);
  serviceStatusLink(now);
  serviceOutputs(now);
  servicePersist();
}
