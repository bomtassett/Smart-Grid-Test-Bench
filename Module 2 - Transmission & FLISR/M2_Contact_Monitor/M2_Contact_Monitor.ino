/*
 * SGTB | Module 2 | Contact monitor firmware
 * Rev 1.1 · November 16, 2026
 * Owner: Mathew Larsen · Citadel Grid Solutions · ELEC 421-81
 *
 * Board: ESP32-DevKitC-32E (ESP32-WROOM-32E), Arduino framework
 * Build: PlatformIO, env esp32dev (src/main.cpp), or Arduino IDE (.ino).
 * Sheet: M2 - Fault Relay Coil Driver Rev 3, page 2
 * Works with: M2_Fault_Injection_Controller Rev 3.1
 *
 * What it does
 *   Reads pole 2 COM-NO of the eight fault relays. The fault-injection
 *   controller tells it which coils it is driving; this board checks every
 *   contact against that and reports back. A contact that disagrees with
 *   its coil for CHECK_MS is a FAIL: either the relay did not operate, or
 *   it changed when no change was commanded.
 *
 * Contact inputs: internal pull-up on, COM to GND, NO to the pin.
 *   LOW = contact closed = relay operated. The pin numbers match the coil
 *   pins on the controller: F1A on GPIO16 here, F1A's coil on GPIO16 there.
 *   Relay contacts bounce for up to a millisecond, so a reading counts only
 *   once it has held for CONTACT_SETTLE_MS.
 *
 * Link, both directions, UART 115200 8N1, one text line per message:
 *   from controller  $C,<seq>,<cmd>*<cs>                        commanded coils
 *   to controller    $S,<ack>,<expected>,<contacts>,<fail>*<cs>  status
 *   Bitmaps are two hex digits, bit 0 F1A, 1 F2A, 2 F1B, 3 F2B, 4 F1C,
 *   5 F2C, 6 F1D, 7 F2D. <cs>: XOR of the characters between $ and *.
 *   Every valid $C gets a $S back at once; a $S also goes out whenever a
 *   contact or a FAIL changes. With no $C for LINK_TIMEOUT_MS the checks
 *   pause, because this board no longer knows what to expect.
 *
 * USB serial (115200 baud) prints a readable log of the same events.
 */

#include <Arduino.h>

// ======================================================================
// Settings
// ======================================================================

const uint32_t CHECK_MS          = 20;   // contact must follow its coil within this
const uint32_t CONTACT_SETTLE_MS = 3;    // a reading must hold this long to count (bounce)
const uint32_t LINK_TIMEOUT_MS   = 300;  // no command for this long = link down
const uint32_t STATUS_MIN_GAP_MS = 2;    // limits status lines during contact bounce
const uint32_t LINK_BAUD         = 115200;
const uint32_t SERIAL_BAUD       = 115200;

// ======================================================================
// Pins
// ======================================================================

const uint8_t NUM_RELAYS = 8;
// Order = bit order on the link: F1A, F2A, F1B, F2B, F1C, F2C, F1D, F2D
const uint8_t     CONTACT_PIN[NUM_RELAYS] = { 16, 17, 18, 19, 21, 22, 23, 25 };
const char *const RELAY_NAME[NUM_RELAYS]  = { "F1A", "F2A", "F1B", "F2B",
                                              "F1C", "F2C", "F1D", "F2D" };

// UART2 to the controller. Give the pins to begin() every time: the core's
// default UART2 pins are 16 and 17, which here are contact inputs.
const uint8_t PIN_LINK_TX = 32;   // to controller GPIO33
const uint8_t PIN_LINK_RX = 33;   // from controller GPIO32

// ======================================================================
// State
// ======================================================================

struct Check {
  bool     expected;       // coil on, as commanded by the controller
  uint32_t expectedAt;     // when that command arrived
  bool     raw;            // pin reading, bounce and all
  uint32_t rawSince;       // when the pin reading last changed
  bool     closed;         // settled contact state
  bool     mismatch;       // settled state disagrees with the command now
  uint32_t mismatchSince;
  bool     failed;
};

// What happened to a relay in one pass. Logged after the status has gone out.
const uint8_t EV_FOLLOWED   = 1;   // contact settled where its coil command says
const uint8_t EV_UNCOMMANDED = 2;  // contact settled against its coil command
const uint8_t EV_FAIL       = 4;
const uint8_t EV_OK         = 8;

Check    chk[NUM_RELAYS];
bool     linkUp       = false;
uint32_t lastCmdAt    = 0;
unsigned lastSeq      = 0;
uint8_t  sentExpected = 0, sentContacts = 0, sentFail = 0;
uint32_t lastStatusAt = 0;
bool     statusDue    = false;
char     rxBuf[48];
uint8_t  rxLen        = 0;
bool     rxInFrame    = false;

// ======================================================================
// Helpers
// ======================================================================

uint8_t lineChecksum(const char *s, size_t n) {
  uint8_t x = 0;
  for (size_t i = 0; i < n; i++) x ^= (uint8_t)s[i];
  return x;
}

uint8_t bitsOf(bool Check::*field) {
  uint8_t bits = 0;
  for (uint8_t r = 0; r < NUM_RELAYS; r++) {
    if (chk[r].*field) bits |= (uint8_t)(1u << r);
  }
  return bits;
}

void sendStatus(uint32_t now) {
  uint8_t e = bitsOf(&Check::expected);
  uint8_t c = bitsOf(&Check::closed);
  uint8_t f = bitsOf(&Check::failed);
  char body[32];
  int n = snprintf(body, sizeof(body), "S,%u,%02X,%02X,%02X",
                   lastSeq, (unsigned)e, (unsigned)c, (unsigned)f);
  Serial2.printf("$%s*%02X\n", body, (unsigned)lineChecksum(body, (size_t)n));
  sentExpected = e;
  sentContacts = c;
  sentFail     = f;
  lastStatusAt = now;
  statusDue    = false;
}

void onCommand(unsigned seq, uint8_t cmd, uint32_t now) {
  lastSeq   = seq;
  lastCmdAt = now;
  bool    cameUp  = !linkUp;
  uint8_t changed = 0;
  linkUp = true;
  for (uint8_t r = 0; r < NUM_RELAYS; r++) {
    bool on = (cmd >> r) & 1;
    if (chk[r].expected != on) {
      chk[r].expected   = on;
      chk[r].expectedAt = now;
      changed |= (uint8_t)(1u << r);
    }
  }
  sendStatus(now);   // answer first; the USB log below can take a few ms

  if (cameUp) {
    Serial.printf("LINK up: checking contacts against the controller's commands t_ms=%lu\n",
                  (unsigned long)now);
  }
  for (uint8_t r = 0; r < NUM_RELAYS; r++) {
    if ((changed >> r) & 1) {
      Serial.printf("CMD %s %s t_ms=%lu\n", RELAY_NAME[r],
                    chk[r].expected ? "ON" : "OFF", (unsigned long)now);
    }
  }
}

void processLine(uint32_t now) {
  rxBuf[rxLen] = '\0';
  char *star = strchr(rxBuf, '*');
  if (star == nullptr) return;
  unsigned cs;
  if (sscanf(star + 1, "%2x", &cs) != 1) return;
  if (lineChecksum(rxBuf, (size_t)(star - rxBuf)) != (uint8_t)cs) {
    Serial.printf("LINK damaged line dropped t_ms=%lu\n", (unsigned long)now);
    return;
  }
  *star = '\0';
  unsigned seq, cmd;
  if (sscanf(rxBuf, "C,%u,%x", &seq, &cmd) == 2) {
    onCommand(seq, (uint8_t)cmd, now);
  }
}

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
      rxInFrame = false;
    }
  }

  if (linkUp && (now - lastCmdAt) > LINK_TIMEOUT_MS) {
    linkUp = false;
    for (uint8_t r = 0; r < NUM_RELAYS; r++) {
      chk[r].mismatch = false;
      chk[r].failed   = false;
    }
    Serial.printf("LINK lost: no command for %lu ms, checks paused t_ms=%lu\n",
                  (unsigned long)LINK_TIMEOUT_MS, (unsigned long)now);
  }
}

// Runs every loop: reads the contacts and applies the CHECK_MS rule.
void serviceContacts(uint32_t now) {
  uint8_t ev[NUM_RELAYS];

  for (uint8_t r = 0; r < NUM_RELAYS; r++) {
    Check &c = chk[r];
    ev[r] = 0;

    // Settle the reading first, so bounce is never mistaken for a change.
    bool raw = digitalRead(CONTACT_PIN[r]) == LOW;
    if (raw != c.raw) {
      c.raw      = raw;
      c.rawSince = now;
    }
    if (c.raw != c.closed && (now - c.rawSince) >= CONTACT_SETTLE_MS) {
      c.closed = c.raw;
      if (linkUp) ev[r] |= (c.closed == c.expected) ? EV_FOLLOWED : EV_UNCOMMANDED;
    }
    if (!linkUp) continue;

    if (c.closed == c.expected) {
      if (c.failed) ev[r] |= EV_OK;
      c.mismatch = false;
      c.failed   = false;
    } else if (!c.mismatch) {
      c.mismatch      = true;
      c.mismatchSince = now;
    } else if (!c.failed && (now - c.mismatchSince) >= CHECK_MS) {
      c.failed = true;
      ev[r] |= EV_FAIL;
    }
  }

  // Status to the controller before the USB log, which can take a few ms.
  if (linkUp) {
    if (bitsOf(&Check::closed) != sentContacts || bitsOf(&Check::failed) != sentFail ||
        bitsOf(&Check::expected) != sentExpected) {
      statusDue = true;
    }
    if (statusDue && (now - lastStatusAt) >= STATUS_MIN_GAP_MS) {
      sendStatus(now);
    }
  }

  for (uint8_t r = 0; r < NUM_RELAYS; r++) {
    const Check &c = chk[r];
    if (ev[r] & EV_FOLLOWED) {
      // rawSince is when the contact stopped bouncing. It can be earlier than
      // the command's arrival if the link was slow; show that as 0.
      int32_t dt = (int32_t)(c.rawSince - c.expectedAt);
      if (dt < 0) dt = 0;
      Serial.printf("%s %s %ld ms after its command\n", RELAY_NAME[r],
                    c.closed ? "closed" : "opened", (long)dt);
    }
    if (ev[r] & EV_UNCOMMANDED) {
      Serial.printf("%s %s with no command to do so t_ms=%lu\n", RELAY_NAME[r],
                    c.closed ? "closed" : "opened", (unsigned long)now);
    }
    if (ev[r] & EV_FAIL) {
      Serial.printf("FAIL %s expected %s, contact %s t_ms=%lu\n", RELAY_NAME[r],
                    c.expected ? "ON (closed)" : "OFF (open)",
                    c.closed ? "closed" : "open", (unsigned long)now);
    }
    if (ev[r] & EV_OK) {
      Serial.printf("OK %s contact now matches t_ms=%lu\n", RELAY_NAME[r], (unsigned long)now);
    }
  }
}

// ======================================================================
// Setup and loop
// ======================================================================

void setup() {
  for (uint8_t r = 0; r < NUM_RELAYS; r++) {
    pinMode(CONTACT_PIN[r], INPUT_PULLUP);
  }
  Serial.begin(SERIAL_BAUD);
  Serial2.begin(LINK_BAUD, SERIAL_8N1, PIN_LINK_RX, PIN_LINK_TX);
  delay(10);
  for (uint8_t r = 0; r < NUM_RELAYS; r++) {
    bool closedNow = digitalRead(CONTACT_PIN[r]) == LOW;
    chk[r] = Check{ false, 0, closedNow, 0, closedNow, false, 0, false };
  }

  delay(200);
  Serial.printf("\nSGTB M2 contact monitor Rev 1.1\n");
  Serial.printf("Contacts F1A 16  F2A 17  F1B 18  F2B 19  F1C 21  F2C 22  F1D 23  F2D 25\n");
  Serial.printf("Link     TX 32 -> controller 33, RX 33 <- controller 32, %lu baud\n",
                (unsigned long)LINK_BAUD);
  Serial.printf("Waiting for the controller; checks start with its first command\n");
}

void loop() {
  uint32_t now = millis();
  serviceLink(now);
  serviceContacts(now);
}
