/*
 * SGTB | Module 2 | Fault-injection controller firmware
 * Rev 3.2 · December 3, 2026
 * Owner: Mathew Larsen · Citadel Grid Solutions · ELEC 421-81
 *
 * Board: ESP32-DevKitC-32E (ESP32-WROOM-32E), Arduino framework
 * Build: PlatformIO, env esp32dev (src/main.cpp), or Arduino IDE (.ino).
 *        Same code in both.
 * Sheets: M2 - Single Branch Breadboard Layout Rev 3, page 2
 *         M2 - Single Branch Test Wiring Rev 2
 *         M2 - Fault Injection LED Test Wiring and Pin Map Rev 3
 *         M2 - Fault Relay Coil Driver Rev 3
 * Works with: M2_Contact_Monitor Rev 1.1 on a second ESP32
 *
 * Buttons (dry contact to GND)
 *   SEL_A..SEL_D   choose the branch the next fault goes to (A at power-up)
 *   SHORT          F1 on and held       short to neutral through R_lim
 *   OPEN           F2 on and held       open conductor (F2 is NC in series)
 *   INTERMITTENT   F1 pulsed on/off     intermittent short
 *   FAULT_RESET    F1 and F2 off on every branch
 *
 * Output convention, the same for the LED build and the relay build
 *   GPIO HIGH = coil on  = fault applied (LED lit in the LED build)
 *   GPIO LOW  = coil off = no fault. This is the power-up state.
 *
 * Relay contact checks
 *   Pole 2 COM-NO of every F relay goes to the contact monitor ESP32.
 *   This controller tells the monitor which relays it is driving; the
 *   monitor checks each contact against that and reports back. Link, both
 *   directions, UART 115200 8N1, one text line per message:
 *     to monitor    $C,<seq>,<cmd>*<cs>                       commanded coils
 *     from monitor  $S,<ack>,<expected>,<contacts>,<fail>*<cs> status
 *   <seq>, <ack>: 0-255. Bitmaps are two hex digits, bit 0 F1A, 1 F2A,
 *   2 F1B, 3 F2B, 4 F1C, 5 F2C, 6 F1D, 7 F2D. <cs>: XOR of the characters
 *   between $ and *, two hex digits. A $C goes out the moment a coil
 *   changes, before anything is printed, and every 100 ms; the monitor
 *   answers each one with a $S.
 *   With no monitor answering, the controller runs without the checks.
 *
 * USB serial lines (115200 baud). REPORT stands in for the report to
 * Module 4 until that link is defined; t_ms is ms since power-up.
 *   REPORT branch=A fault_id=1 fault=SHORT t_ms=12345
 *   CONFIRM relay=F1A operated after 8 ms     (relay, 3 ms settle, about 2 ms of link)
 *   FAIL relay=F1A commanded=ON contact=OPEN t_ms=12365 ...
 *
 * Serial monitor keys do the same as the buttons, for testing:
 *   a b c d  select branch    s  short    o  open
 *   i        intermittent     r  reset    ?  status
 */

#include <Arduino.h>

// ======================================================================
// Settings
// ======================================================================

// Intermittent fault timing. Workbook CAP-M2-08 assumes on 50 to 200 ms,
// off 200 to 1000 ms, at least three cycles.
const uint32_t INTERMITTENT_ON_MS  = 200;
const uint32_t INTERMITTENT_OFF_MS = 800;

// Number of on/off cycles, then F1 stays off and the branch stays faulted
// (no new fault accepted) until FAULT_RESET.
// 3 for the relay build: the protection trips on the first pulse anyway,
// and stopping after three spares F1's contacts (CAP-M2-08 asks for at
// least three). 0 = keep pulsing until FAULT_RESET, for the LED build.
const uint16_t INTERMITTENT_CYCLES = 3;

// false = one fault on the whole bench at a time. A second fault is
//         refused until FAULT_RESET.
// true  = one fault per branch, so faults on different branches can be
//         applied together.
const bool ALLOW_FAULTS_ON_SEVERAL_BRANCHES = false;

// Link to the contact monitor
const uint32_t LINK_BAUD         = 115200;
const uint32_t LINK_HEARTBEAT_MS = 100;  // resend the coil states this often
const uint32_t LINK_ACK_MS       = 8;    // resend if not acknowledged in this time
const uint8_t  LINK_RETRIES      = 3;
const uint32_t LINK_TIMEOUT_MS   = 300;  // no status for this long = link down

// The monitor's contact window (CHECK_MS in M2_Contact_Monitor). Each
// intermittent step has to be longer, or every pulse would read as a FAIL.
const uint32_t MONITOR_CHECK_MS = 20;
static_assert(INTERMITTENT_ON_MS > MONITOR_CHECK_MS && INTERMITTENT_OFF_MS > MONITOR_CHECK_MS,
              "intermittent steps must be longer than the monitor's check window");
static_assert(LINK_ACK_MS < MONITOR_CHECK_MS,
              "a resend has to reach the monitor inside its check window");

const uint32_t DEBOUNCE_MS = 30;
const uint32_t SERIAL_BAUD = 115200;

// ======================================================================
// Pins
// ======================================================================

struct BranchPins {
  char    id;
  uint8_t f1;       // DRV_F1x: F1 coil. NO contact, closes the short to neutral.
  uint8_t f2;       // DRV_F2x: F2 coil. NC contact in series, opens the conductor.
  uint8_t sel;      // SEL_x:   branch select button
  bool    selExt;   // true = input-only pin, needs the external 10 k pull-up
};

const BranchPins BRANCH[] = {
  { 'A', 16, 17, 34, true  },
  { 'B', 18, 19, 36, true  },
  { 'C', 21, 22, 39, true  },
  { 'D', 23, 25, 27, false },
};
const uint8_t NUM_BRANCHES = sizeof(BRANCH) / sizeof(BRANCH[0]);

const uint8_t PIN_SHORT        = 13;
const uint8_t PIN_OPEN         = 14;
const uint8_t PIN_INTERMITTENT = 4;
const uint8_t PIN_FAULT_RESET  = 35;

// GPIO34, 35, 36 and 39 are input only, with no internal pull-up. Fit their
// 10 k pull-ups to 3V3 even where no button is wired, or the pin floats and
// selects a branch or resets at random.

// UART2 to the contact monitor. Give the pins to begin() every time: the
// core's default UART2 pins are 16 and 17, which here are coil outputs.
const uint8_t PIN_LINK_TX = 32;   // to monitor GPIO33
const uint8_t PIN_LINK_RX = 33;   // from monitor GPIO32

// ======================================================================
// Types and state
// ======================================================================

enum FaultType : uint8_t {
  FAULT_NONE         = 0,
  FAULT_SHORT        = 1,
  FAULT_OPEN         = 2,
  FAULT_INTERMITTENT = 3,
};

struct BranchState {
  FaultType fault;
  bool      f1On;
  uint32_t  stepStart;   // intermittent: when the current on or off step began
  uint16_t  cycles;      // intermittent: on/off cycles finished
};

struct Button {
  uint8_t  pin;
  bool     pressed;      // debounced state, true = pressed
  bool     raw;          // last reading
  uint32_t rawSince;     // when the reading last changed
};

// One per relay: [branch][0 = F1, 1 = F2]. Bit (2 * branch + k) on the link.
struct RelayCheck {
  bool     cmdOn;           // what this controller is driving
  uint32_t cmdAt;           // when cmdOn last changed
  bool     closed;          // last contact state from the monitor
  bool     failed;          // monitor reports a FAIL for this relay
  bool     confirmPending;  // print CONFIRM when the contact first follows
};

BranchState st[NUM_BRANCHES];
RelayCheck  rc[NUM_BRANCHES][2];
uint8_t     selected = 0;          // index into BRANCH, A at power-up

Button btnSel[NUM_BRANCHES];
Button btnShort, btnOpen, btnIntermittent, btnReset;

// link state
bool     linkUp        = false;
uint32_t lastStatusAt  = 0;
uint8_t  txSeq         = 0;
bool     cmdDirty      = true;     // send the coil states on the next pass
bool     awaitingAck   = false;
uint8_t  retries       = 0;
uint32_t lastSentAt    = 0;
uint8_t  monExpected   = 0;        // what the monitor says it expects
char     rxBuf[48];
uint8_t  rxLen         = 0;
bool     rxInFrame     = false;

bool     releasePending = false;
uint32_t releaseAt      = 0;

// ======================================================================
// Helpers
// ======================================================================

const char *faultName(FaultType f) {
  switch (f) {
    case FAULT_SHORT:        return "SHORT";
    case FAULT_OPEN:         return "OPEN";
    case FAULT_INTERMITTENT: return "INTERMITTENT";
    default:                 return "NONE";
  }
}

void relayName(uint8_t b, uint8_t k, char *out) {
  out[0] = 'F';
  out[1] = (char)('1' + k);
  out[2] = BRANCH[b].id;
  out[3] = '\0';
}

uint8_t commandBits() {
  uint8_t bits = 0;
  for (uint8_t b = 0; b < NUM_BRANCHES; b++) {
    for (uint8_t k = 0; k < 2; k++) {
      if (rc[b][k].cmdOn) bits |= (uint8_t)(1u << (2 * b + k));
    }
  }
  return bits;
}

void setCommand(uint8_t b, uint8_t k, bool on) {
  RelayCheck &c = rc[b][k];
  if (c.cmdOn != on) {
    c.cmdOn  = on;
    c.cmdAt  = millis();
    cmdDirty = true;
  }
}

void driveF1(uint8_t b, bool on) {
  digitalWrite(BRANCH[b].f1, on ? HIGH : LOW);
  st[b].f1On = on;
  setCommand(b, 0, on);
}

void driveF2(uint8_t b, bool on) {
  digitalWrite(BRANCH[b].f2, on ? HIGH : LOW);
  setCommand(b, 1, on);
}

// A pressed button pulls its pin to GND.
bool readButton(const Button &btn) {
  return digitalRead(btn.pin) == LOW;
}

void initButton(Button &btn, uint8_t pin, uint32_t now) {
  btn.pin      = pin;
  btn.raw      = readButton(btn);
  btn.pressed  = btn.raw;          // a button held at power-up is not a press
  btn.rawSince = now;
}

// Returns true once per press, after the contact has been steady for
// DEBOUNCE_MS. Releases return false.
bool pressedEdge(Button &btn, uint32_t now) {
  bool r = readButton(btn);
  if (r != btn.raw) {
    btn.raw      = r;
    btn.rawSince = now;
  }
  if (btn.raw != btn.pressed && (now - btn.rawSince) >= DEBOUNCE_MS) {
    btn.pressed = btn.raw;
    return btn.pressed;
  }
  return false;
}

// ======================================================================
// Link to the contact monitor
// ======================================================================

uint8_t lineChecksum(const char *s, size_t n) {
  uint8_t x = 0;
  for (size_t i = 0; i < n; i++) x ^= (uint8_t)s[i];
  return x;
}

void sendCommand(uint32_t now) {
  char body[16];
  txSeq++;
  int n = snprintf(body, sizeof(body), "C,%u,%02X", (unsigned)txSeq, (unsigned)commandBits());
  Serial2.printf("$%s*%02X\n", body, (unsigned)lineChecksum(body, (size_t)n));
  lastSentAt  = now;
  awaitingAck = true;
}

// Sends the coil states at once if they have changed. Called right after a
// coil is driven and before anything is printed: a long USB print can hold
// the loop for tens of ms, and the monitor has to hear about a coil change
// before the contact has sat in its new state for the check window.
void pushCommand(uint32_t now) {
  if (!cmdDirty) return;
  cmdDirty = false;
  retries  = 0;
  sendCommand(now);
}

void linkDown(uint32_t now) {
  linkUp = false;
  releasePending = false;
  for (uint8_t b = 0; b < NUM_BRANCHES; b++) {
    for (uint8_t k = 0; k < 2; k++) {
      rc[b][k].failed         = false;
      rc[b][k].confirmPending = false;
    }
  }
  Serial.printf("FAIL LINK contact monitor not answering: relay contact checks off t_ms=%lu\n",
                (unsigned long)now);
}

void onStatus(unsigned ack, uint8_t expected, uint8_t contacts, uint8_t fail, uint32_t now) {
  lastStatusAt = now;
  monExpected  = expected;
  if (!linkUp) {
    linkUp = true;
    for (uint8_t b = 0; b < NUM_BRANCHES; b++) {
      rc[b][0].failed = false;
      rc[b][1].failed = false;
    }
    Serial.printf("LINK contact monitor answering: relay contact checks on\n");
  }
  if (awaitingAck && ack == txSeq) {
    awaitingAck = false;
    retries     = 0;
  }

  char name[4];
  for (uint8_t b = 0; b < NUM_BRANCHES; b++) {
    for (uint8_t k = 0; k < 2; k++) {
      RelayCheck &c = rc[b][k];
      uint8_t bit = (uint8_t)(2 * b + k);
      bool closed = (contacts >> bit) & 1;
      bool failed = (fail >> bit) & 1;
      bool expOn  = (expected >> bit) & 1;
      c.closed = closed;
      relayName(b, k, name);

      if (c.confirmPending && c.cmdOn && closed && !failed) {
        Serial.printf("CONFIRM relay=%s operated after %lu ms\n",
                      name, (unsigned long)(now - c.cmdAt));
        c.confirmPending = false;
      }
      if (failed && !c.failed) {
        c.confirmPending = false;
        if (expOn) {
          Serial.printf("FAIL relay=%s commanded=ON contact=OPEN t_ms=%lu: check coil, driver, pole 2 wiring\n",
                        name, (unsigned long)now);
        } else {
          Serial.printf("FAIL relay=%s commanded=OFF contact=CLOSED t_ms=%lu: contact stuck or pole 2 wiring\n",
                        name, (unsigned long)now);
        }
      } else if (!failed && c.failed) {
        Serial.printf("OK relay=%s contact now matches t_ms=%lu\n", name, (unsigned long)now);
      }
      c.failed = failed;
    }
  }

  if (releasePending && contacts == 0 && expected == 0) {
    Serial.printf("CONFIRM all fault relays released after %lu ms\n",
                  (unsigned long)(now - releaseAt));
    releasePending = false;
  }
}

// Handles one complete line, without the leading $ and trailing newline.
void processLine(uint32_t now) {
  rxBuf[rxLen] = '\0';
  char *star = strchr(rxBuf, '*');
  if (star == nullptr) return;
  unsigned cs;
  if (sscanf(star + 1, "%2x", &cs) != 1) return;
  if (lineChecksum(rxBuf, (size_t)(star - rxBuf)) != (uint8_t)cs) return;   // damaged: drop it
  *star = '\0';
  unsigned ack, expected, contacts, fail;
  if (sscanf(rxBuf, "S,%u,%x,%x,%x", &ack, &expected, &contacts, &fail) == 4) {
    onStatus(ack, (uint8_t)expected, (uint8_t)contacts, (uint8_t)fail, now);
  }
}

// Runs every loop: reads the monitor's replies, sends coil states.
void serviceLink(uint32_t now) {
  while (Serial2.available() > 0) {
    char c = (char)Serial2.read();
    if (c == '$') {
      rxInFrame = true;
      rxLen     = 0;
    } else if (!rxInFrame) {
      // wait for the start of a line
    } else if (c == '\n' || c == '\r') {
      processLine(now);
      rxInFrame = false;
    } else if (rxLen < sizeof(rxBuf) - 1) {
      rxBuf[rxLen++] = c;
    } else {
      rxInFrame = false;   // too long: not one of ours
    }
  }

  if (cmdDirty) {
    pushCommand(now);
  } else if (awaitingAck && (now - lastSentAt) >= LINK_ACK_MS) {
    if (retries < LINK_RETRIES) {
      retries++;
      sendCommand(now);
    } else {
      awaitingAck = false;         // the timeout below reports it
    }
  } else if ((now - lastSentAt) >= LINK_HEARTBEAT_MS) {
    sendCommand(now);
  }

  if (linkUp && (now - lastStatusAt) > LINK_TIMEOUT_MS) {
    linkDown(now);
  }
}

// ======================================================================
// Actions
// ======================================================================

void selectBranch(uint8_t b) {
  if (b >= NUM_BRANCHES) return;
  selected = b;
  Serial.printf("SELECT branch=%c\n", BRANCH[b].id);
}

void applyFault(FaultType f, uint32_t now) {
  uint8_t b = selected;

  // Refuse if this branch already has a fault, or, when only one fault is
  // allowed on the bench, if any branch has one.
  for (uint8_t i = 0; i < NUM_BRANCHES; i++) {
    bool blocks = (i == b) || !ALLOW_FAULTS_ON_SEVERAL_BRANCHES;
    if (blocks && st[i].fault != FAULT_NONE) {
      Serial.printf("REFUSED %s on %c: branch %c already has %s. Press FAULT_RESET.\n",
                    faultName(f), BRANCH[b].id, BRANCH[i].id, faultName(st[i].fault));
      return;
    }
  }

  st[b].fault = f;
  switch (f) {
    case FAULT_SHORT:
      driveF1(b, true);
      rc[b][0].confirmPending = linkUp;
      break;
    case FAULT_OPEN:
      driveF2(b, true);
      rc[b][1].confirmPending = linkUp;
      break;
    case FAULT_INTERMITTENT:
      st[b].cycles    = 0;
      st[b].stepStart = now;
      driveF1(b, true);            // first on step starts now
      rc[b][0].confirmPending = linkUp;
      break;
    default:
      return;
  }
  pushCommand(millis());         // the monitor hears first, then the USB line

  Serial.printf("REPORT branch=%c fault_id=%u fault=%s t_ms=%lu\n",
                BRANCH[b].id, (unsigned)f, faultName(f), (unsigned long)now);
}

void resetAll(uint32_t now) {
  bool anyOn = commandBits() != 0;
  for (uint8_t b = 0; b < NUM_BRANCHES; b++) {
    driveF1(b, false);
    driveF2(b, false);
    st[b].fault     = FAULT_NONE;
    st[b].stepStart = 0;
    st[b].cycles    = 0;
    rc[b][0].confirmPending = false;
    rc[b][1].confirmPending = false;
  }
  pushCommand(millis());
  releasePending = anyOn && linkUp;
  releaseAt      = now;
  Serial.printf("RESET all faults cleared t_ms=%lu\n", (unsigned long)now);
}

// Runs every loop. Toggles F1 on any branch with an intermittent fault.
void serviceIntermittent(uint32_t now) {
  for (uint8_t b = 0; b < NUM_BRANCHES; b++) {
    BranchState &s = st[b];
    if (s.fault != FAULT_INTERMITTENT) continue;
    if (INTERMITTENT_CYCLES != 0 && s.cycles >= INTERMITTENT_CYCLES) continue;

    uint32_t elapsed = now - s.stepStart;
    if (s.f1On) {
      if (elapsed >= INTERMITTENT_ON_MS) {
        driveF1(b, false);
        pushCommand(millis());
        s.stepStart = now;
        s.cycles++;
        if (INTERMITTENT_CYCLES != 0 && s.cycles >= INTERMITTENT_CYCLES) {
          Serial.printf("INTERMITTENT branch=%c done after %u cycles, held until FAULT_RESET\n",
                        BRANCH[b].id, (unsigned)s.cycles);
        }
      }
    } else if (elapsed >= INTERMITTENT_OFF_MS) {
      driveF1(b, true);
      pushCommand(millis());
      s.stepStart = now;
    }
  }
}

void printStatus() {
  Serial.printf("STATUS selected=%c", BRANCH[selected].id);
  for (uint8_t b = 0; b < NUM_BRANCHES; b++) {
    Serial.printf("  %c=%s", BRANCH[b].id, faultName(st[b].fault));
  }
  Serial.printf("\n");
  if (!linkUp) {
    Serial.printf("LINK contact monitor not answering: relay contact checks off\n");
    return;
  }
  Serial.printf("LINK up, monitor expects %02X, controller drives %02X\n",
                (unsigned)monExpected, (unsigned)commandBits());
  Serial.printf("CONTACTS");
  char name[4];
  for (uint8_t b = 0; b < NUM_BRANCHES; b++) {
    for (uint8_t k = 0; k < 2; k++) {
      relayName(b, k, name);
      Serial.printf("  %s=%s%s", name, rc[b][k].closed ? "closed" : "open",
                    rc[b][k].failed ? "(FAIL)" : "");
    }
  }
  Serial.printf("\n");
}

void handleSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    uint32_t now = millis();       // fresh for each key: a status print takes time
    switch (c) {
      case 'a': case 'A': selectBranch(0); break;
      case 'b': case 'B': selectBranch(1); break;
      case 'c': case 'C': selectBranch(2); break;
      case 'd': case 'D': selectBranch(3); break;
      case 's': case 'S': applyFault(FAULT_SHORT, now); break;
      case 'o': case 'O': applyFault(FAULT_OPEN, now); break;
      case 'i': case 'I': applyFault(FAULT_INTERMITTENT, now); break;
      case 'r': case 'R': resetAll(now); break;
      case '?':           printStatus(); break;
      default:            break;   // ignore newlines and anything else
    }
  }
}

// ======================================================================
// Setup and loop
// ======================================================================

void setup() {
  // Outputs first, held LOW, so no fault relay can pull in at power-up.
  for (uint8_t b = 0; b < NUM_BRANCHES; b++) {
    digitalWrite(BRANCH[b].f1, LOW);
    digitalWrite(BRANCH[b].f2, LOW);
    pinMode(BRANCH[b].f1, OUTPUT);
    pinMode(BRANCH[b].f2, OUTPUT);
    digitalWrite(BRANCH[b].f1, LOW);
    digitalWrite(BRANCH[b].f2, LOW);
    st[b].fault     = FAULT_NONE;
    st[b].f1On      = false;
    st[b].stepStart = 0;
    st[b].cycles    = 0;
    for (uint8_t k = 0; k < 2; k++) {
      rc[b][k] = RelayCheck{ false, 0, false, false, false };
    }
  }

  Serial.begin(SERIAL_BAUD);
  Serial2.begin(LINK_BAUD, SERIAL_8N1, PIN_LINK_RX, PIN_LINK_TX);

  for (uint8_t b = 0; b < NUM_BRANCHES; b++) {
    pinMode(BRANCH[b].sel, BRANCH[b].selExt ? INPUT : INPUT_PULLUP);
  }
  pinMode(PIN_SHORT,        INPUT_PULLUP);
  pinMode(PIN_OPEN,         INPUT_PULLUP);
  pinMode(PIN_INTERMITTENT, INPUT_PULLUP);
  pinMode(PIN_FAULT_RESET,  INPUT);       // external 10 k pull-up
  delay(10);                              // let the pull-ups settle

  uint32_t now = millis();
  for (uint8_t b = 0; b < NUM_BRANCHES; b++) {
    initButton(btnSel[b], BRANCH[b].sel, now);
  }
  initButton(btnShort,        PIN_SHORT,        now);
  initButton(btnOpen,         PIN_OPEN,         now);
  initButton(btnIntermittent, PIN_INTERMITTENT, now);
  initButton(btnReset,        PIN_FAULT_RESET,  now);

  // A select line already held LOW at power-up (a rotary selector) wins
  // over the default of branch A.
  for (uint8_t b = 0; b < NUM_BRANCHES; b++) {
    if (btnSel[b].pressed) {
      selected = b;
      break;
    }
  }

  delay(200);   // gives the serial monitor time to attach after a reset
  Serial.printf("\nSGTB M2 fault-injection controller Rev 3.2\n");
  Serial.printf("Coils    F1A 16  F2A 17  F1B 18  F2B 19  F1C 21  F2C 22  F1D 23  F2D 25\n");
  Serial.printf("Buttons  SEL_A 34  SEL_B 36  SEL_C 39  SEL_D 27  SHORT 13  OPEN 14  INT 4  RESET 35\n");
  Serial.printf("Link     TX 32 -> monitor 33, RX 33 <- monitor 32, %lu baud\n", (unsigned long)LINK_BAUD);
  if (INTERMITTENT_CYCLES == 0) {
    Serial.printf("Intermittent %lu ms on, %lu ms off, until FAULT_RESET\n",
                  (unsigned long)INTERMITTENT_ON_MS, (unsigned long)INTERMITTENT_OFF_MS);
  } else {
    Serial.printf("Intermittent %lu ms on, %lu ms off, %u cycles, then held until FAULT_RESET\n",
                  (unsigned long)INTERMITTENT_ON_MS, (unsigned long)INTERMITTENT_OFF_MS,
                  (unsigned)INTERMITTENT_CYCLES);
  }
  Serial.printf("LINK waiting for the contact monitor: relay contact checks off until it answers\n");
  Serial.printf("Keys: a-d select, s short, o open, i intermittent, r reset, ? status\n");
  printStatus();
  cmdDirty   = true;
  lastSentAt = millis();
}

void loop() {
  uint32_t now = millis();

  // Read every button each pass so the debounce timers keep running.
  bool reset = pressedEdge(btnReset, now);
  bool sel[NUM_BRANCHES];
  for (uint8_t b = 0; b < NUM_BRANCHES; b++) {
    sel[b] = pressedEdge(btnSel[b], now);
  }
  bool shortPress = pressedEdge(btnShort, now);
  bool openPress  = pressedEdge(btnOpen, now);
  bool intPress   = pressedEdge(btnIntermittent, now);

  if (reset) {
    resetAll(now);               // reset wins over a fault pressed in the same pass
  } else {
    for (uint8_t b = 0; b < NUM_BRANCHES; b++) {
      if (sel[b]) selectBranch(b);
    }
    if (shortPress) applyFault(FAULT_SHORT, now);
    if (openPress)  applyFault(FAULT_OPEN, now);
    if (intPress)   applyFault(FAULT_INTERMITTENT, now);
  }

  handleSerial();
  now = millis();                // printing above can take tens of ms
  serviceIntermittent(now);
  serviceLink(now);
}
