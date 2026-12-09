# M2 switchyard controller, switchyard A (West Ashley), Rev 1

ESP32-DevKitC-32E firmware for the SGTB Module 2 switchyard A controller:
protection (87, 50, 27), isolation check, 86 lockout, restoration through
one tie over CAN, the donor role for a neighbor, return to normal, the ICD-4
link to the Module 4 node, and a 5 s fault record. All four relays are
normally open, so every switch opens whenever the controller is off,
restarting or without its relay supply (see
[Relays and power-up](#relays-and-power-up-changed)).

Every value comes from the SGTB Design Report of November 3, 2026
(Appendix F Module 2, Appendix E ICD-4, Appendix C). Where the report leaves
something open, the firmware marks the choice **PROPOSED**; all of them are
listed below. Where the firmware departs from the report, it says
**CHANGED**.

## Pins

| Signal | GPIO | Source |
|---|---|---|
| I_send (CT1) | 36, ADC1_0 | Figure F.M2.3 |
| I_recv (CT2) | 39, ADC1_3 | Figure F.M2.3 |
| V_recv (VT) | 34, ADC1_6 | Figure F.M2.3 |
| LED_NORMAL / TRIP / 86 / FAIL | 32 / 33 / 23 / 13 | Figure F.M2.4, high = lit |
| Aux S1 / S2 / T_AB / T_AD | 25 / 26 / 27 / 14 | Figure F.M2.4, pull-up, LOW = closed |
| BR_RESET | 4 | Figure F.M2.4, internal pull-up |
| RESET_86 | 35 | Figure F.M2.4, **10 kΩ pull-up to 3V3 required** |
| K1 S1 / K2 S2 / K5 T_AB / K6 T_AD drive | 16 / 17 / 18 / 19 | PROPOSED, high = coil on = closed (all NO) |
| TWAI TX / RX to the CAN Pal | 21 / 22 | PROPOSED |
| Node UART TX / RX | 5 / 15 | PROPOSED, strapping pins |
| TRIP to the node | 2 | PROPOSED, strapping pin |

Table F.M2.12 leaves the relay, CAN and node pins as "[pin map]". Nine
signals need pins and only six free pins are not strapping pins, so the
relays and CAN take those six. The node UART and TRIP go on strapping pins
whose boot level they already match: GPIO5 boots high and UART TX idles high,
GPIO15 boots high and the node's TX idles high, GPIO2 must be low or floating
only for download mode and TRIP idles low. The node must not pull TRIP high.

## Relays and power-up (CHANGED)

The report has S1 and S2 normally closed. They are now **normally open**,
like the ties: coil on = switch closed. With every coil off, every switch is
open, so a controller that is unpowered, restarting, crashed or without its
relay supply leaves its section de-energized. The cost: any restart or loss
of control power drops the branch until the controller closes it again.

**Wiring on K1 and K2:** move the main pole from NC to NO, and aux pole 2
from COM-NC to COM-NO. If only one of them moves, the aux contact reads the
opposite of the switch and the firmware reports a switch failure.

**Power-up sequence** (PROPOSED, replaces "sections closed at power-up"):

1. Every coil off. The restart reason prints (power-on, watchdog, brownout...).
2. If a trip or an 86 lockout was saved before the restart, S1 and S2 stay
   open: `zone=BLOCKED` (branch reset returns to normal) or `zone=LOCKOUT_86`
   (lockout reset, then branch reset).
3. If an aux contact reads closed with every coil off: switch failure,
   `zone=STOPPED`, nothing closes.
4. Once the sampler has settled (two cycles, 33 ms), S1 closes with S2 open.
   The 87 is live; the 27 is not, because a dead bus looks like an open
   conductor. An 87 pickup opens S1 and holds the section open, reported
   like a return-to-normal test (TRIP_EVT 0x81).
5. Once V_recv ≥ 21.6 V for 100 ms, protection arms, S2 closes with the 50
   blocked 100 ms, every aux contact is checked, and the zone goes to normal.
   With the 24 VAC off it waits at step 4, NORMAL LED blinking.

Closing S1 and S2 one at a time also keeps both coils from pulling in at once
on the relay supply.

**Trip state in flash** (PROPOSED). A trip, the 86 count and a lockout are
saved in NVS, so they survive a restart or a power cycle. A flash write
stalls both cores, sampler included, so the save waits until the section is
isolated, no restoration step is being timed, and the 5 s fault record is
complete. Branch reset saves at once, before it closes anything. So:

- A restart within about 5 s of a trip can lose that trip. The power-up
  sequence still closes S1 with the 87 live, so a fault still in place trips
  again.
- A branch reset while the fault record is still filling leaves a gap of a
  few milliseconds in the record.
- The 86 count comes back after a restart and still clears after 60 s in
  normal.

**Watchdog** (PROPOSED). The sampler task (once per cycle) and `loop()`
(every pass) must each check in within 1 s, or the chip restarts and
`setup()` turns every coil off. The `d` dump checks in as it prints.

## Settings (top of `src/main.cpp`)

| Setting | Value | Source |
|---|---|---|
| 87 pickup | I_diff > 0.20 A | Table F.M2.16, starting value |
| 50 pickup | I_send > 0.65 A, blocked 100 ms after a cold close | Table F.M2.16 |
| 27 pickup | V_recv < 12 V and I_send < 0.042 A | Table F.M2.16 |
| Isolation and switch check | aux contacts follow within 200 ms | Table F.M2.16 |
| 86 lockout | 3 pickups, count clears after 60 s in normal | CAP-M2-12 |
| Reply window | 500 ms fixed, up to two repeats to a silent neighbor | Table F.M2.14 |
| Spare capacity | 10 VA − V_recv × I_recv, in 0.1 VA steps | CAP-M2-19 |
| Donor confirmation | tie aux closed, V_recv 22.8 to 25.2 V, within 200 ms | Table F.M2.16 |
| Return-to-normal parallel | 500 ms | CAP-M2-25 |
| Arm protection | V_recv ≥ 21.6 V for 100 ms | PROPOSED |
| Power-up close | S1 first (87 live), S2 once protection arms | PROPOSED |
| Watchdog | 1 s, sampler task and `loop()` | PROPOSED |
| CT1_TRIM, CT2_TRIM, VT_TRIM | 1.000 | set against a meter on the Demo 2 branch |

Sampling is 1920 samples/s from a hardware timer, read in a task on core 0
above everything else. Each channel's 1.32 V bias is tracked over about 2 s
and subtracted, and the elements use a 32-sample sliding RMS. A Python model
of this arithmetic reproduces Table F.M2.5: 87 in 7 samples, 50 in 15, 27 in
32, with no false pickups at peak or lightest load with 4 mV of ADC noise.

## Panel and serial monitor

| LED | Lit when |
|---|---|
| NORMAL | zone in service; blinks during the power-up close, while waiting for the section to be energized |
| TRIP | section tripped, on the tie, blocked, or returning to normal |
| 86 | lockout |
| FAIL | failure to isolate, or a switch failure waiting for an operator check |

Serial keys at 115200 baud: `?` status, `b` branch reset, `l` 86 reset,
`d` dump the fault record as CSV. Every event prints one line, for example:

```
TRIP 87 I_diff=1.002 A I_send=1.253 A I_recv=0.271 A V_recv=22.10 V t_ms=81234 pickups=1
ISOLATED S1 and S2 open 4 ms after the trip
REQUEST k=1 to SY-B and SY-D, S_req=6.71 VA (pre-fault demand)
REPLY SY-B YES spare=7.2 VA
DECIDE donor SY-B (spare 7.2 VA >= 6.71 VA): closing T_AB
RESTORED donor=SY-B bus=23.8 V restoration_ms=512 (isolation to tie closed)
```

## CAN messages (PROPOSED)

F.M2.7 says the identifiers and byte layouts are not yet assigned. Identifier
= base + sender ID (A 0, B 1, C 2, D 3), 125 kbit/s, standard 11-bit frames.
All four switchyards must use the same table.

| Message | Base | Bytes |
|---|---|---|
| tie open | 0x100 | sender, other end, why (0 return to normal, 1 restoration failed, 2 donor tripped) |
| tieClose | 0x110 | requester, donor, event |
| tieClosed, bus OK | 0x120 | donor, requester, ok, V_recv × 10 (2 bytes), event |
| reply YES / NO | 0x130 | neighbor, requester, yes, spare × 10 (2 bytes), NO reason, event, k |
| capabilityRequest(k) | 0x140 | requester, k, target mask, S_req × 10 (2 bytes), event |

NO reasons: 1 not energized, 2 tripped, 3 locked out, 4 no spare, 5 busy
(already offering or feeding), 6 stopped for an operator check.

## ICD-4 choices

ICD-4 says the Module 2 firmware header fixes the bit and code assignments,
so these become the shared definitions once Module 4 agrees.

- **Byte order** little-endian, both ends.
- **CRC** CRC-16/MODBUS over bytes 0 to 29, low byte first: the variant ICD-6 already uses. The ICD says only "CRC-16".
- **No sync byte**: the ICD frames have none. The parser here slides one byte at a time until the CRC matches; the node should do the same.
- **T_MS** time of the latest change in any field except SEQ and I_PROT.
- **SW_STATE** bit 0 S1 closed, 1 S2 closed, 2 either own tie end closed, 3 the far end of the tie closed (donor confirmed it, or this board is the donor). Bits 4 to 6 stay 0: the switchyard never sees the fault buttons (CST-M2-07).
- **TRIP_EVT** 0 none, 1 = 87, 2 = 50, 3 = 27, plus 0x80 for a pickup during a return-to-normal test.
- **FAULT_TYPE** 87 = 1 short, 27 = 2 open, 50 = 4 overload. An 87 pickup while the zone already has a pickup counted reports 3, intermittent.
- **I_PROT** I_send, I_recv, then NaN for I_RESTORE, which no CT here measures.
- **ALARMS** bits 0 to 4 per the ICD; bits 5 and 6 PROPOSED as "no reply from SY-B" and "no reply from SY-D".
- **TRIP line** 20 ms high pulse at each pickup, raised in the same sample as the trip.

## Open items

1. **Fault-record transfer over ICD-4 is not implemented.** The record (5.0 s of I_send, I_recv, I_diff and V_recv at 1920 S/s) is captured in RAM and dumped on USB with `d`. ICD-4.4.1 describes a chunked transfer but no framing to tell chunks from the 32-byte frames (OI-28, Module 2's choice). Frame fields already carry zone, switches, type and time for CAP-M2-24.
2. **Neighbor wait conflicts with two repeats.** Table F.M2.16 has a neighbor wait 1 s after its reply, yet a tie-close can arrive 1.51 s after the first request when the other neighbor needed two repeats. As written, the donor would ignore it. Here a neighbor's offer is extended each time it sees a request of the same event on the bus, addressed to anyone.
3. **Branch reset may not be on the panel.** Figure F.M2.4 wires BR_RESET to GPIO4, but F.M1.3 says Module 1's panel P1 has no branch reset. Until that is settled, `b` on the serial monitor does the same.
4. **Loss of the 24 VAC bus trips on 27.** V_recv drops with no current, which is the open-conductor signature, so every switchyard trips. Neighbors answer NO (tripped), so restoration is blocked. After the bus returns, press branch reset on each branch.
5. **Relay drivers need a base pull-down.** Table F.M2.10 lists 1 kΩ base resistors only. Add 10 kΩ from each base to ground, as on the fault relay driver, so a coil cannot pick up while the GPIO floats during boot. With S1 and S2 normally open this is required: without it, a floating base could close a section before the firmware runs.
6. **Requester waits 220 ms for the donor.** That is 200 ms plus 20 ms for CAN and loop time, so a donor answering at its own 200 ms limit is not lost.
7. **Spare capacity is in VA.** It is the apparent power on the 24 V side (V_recv × I_recv). CAP-M2-19 says watts in one place and VA in Table F.M2.16; Nucor's 0.88 power factor makes them differ.

## Bring-up

1. Build and upload with PlatformIO (check mark, then arrow on the blue bar).
2. With no AC: the restart reason prints, then `POWER-UP closing S1` and `POWER-UP S1 closed: 87 live`. The NORMAL LED blinks and `?` shows `zone=WAIT_BUS` with S1 closed/closed, S2 open/open and both ties open/open (commanded/aux).
3. Apply 24 VAC: `ARMED ... closing S2`, then `NORMAL radial, ties open`. `?` shows V_recv near 24 V and `overruns=0`.
4. Set the trims: compare `?` against a meter for I_send, I_recv and V_recv at peak load. With a healthy line, I_diff must sit well under 0.20 A (CAP-M2-18).
5. CAN Pal termination switch **on** at A (F.M2.5).
6. Inject a short on branch A with the fault controller: `TRIP 87`, `ISOLATED`, then the request sequence. With B and D not yet running, expect `ALARM no reply` and `RC-04`.
7. Restart test: after step 6, wait 5 s and press EN. Expect `RESTART after a trip: S1 and S2 held open` and `zone=BLOCKED`. Branch reset (`b`) returns to normal; press EN again and the power-up sequence closes both sections.
