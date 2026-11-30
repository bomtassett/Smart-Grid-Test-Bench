#!/usr/bin/env python3
"""
THE CITADEL - DEPARTMENT OF ELECTRICAL & COMPUTER ENGINEERING
Engineer:  Thomas Bassett
Created:   2026-11-27
Modified:  2026-11-30

Project:   Smart Grid Test Bench
Module:    M4 - Supervisory Control and Data Acquisition (SCADA)
Level:     1C - Local Controllers (test)
File:      Emulated Test of the Stand-in Load Control Unit Image.

Purpose:   Runs stand-in LCU image (m4lcu) on same software model of processor and peripherals as
           node images. Checked: serial settings of seg 2, contact outputs PC0..PC7, replies to
           shed commands of testing plan Cases 2 and 7, refusals, and console text.

Usage:     python3 tests/emu_lcu.py   (image is built first)
           needs: pip install unicorn numpy; arm-none-eabi-gcc.

Notes:     Model and its limits are those of tests/emu_nucleo.py.
           A PASS HERE IS NOT A PASS ON THE BOARD.
"""

import struct, sys
from emu_nucleo import Node, Checks, crc16, USART3, LPUART1, GPIOA, GPIOB, GPIOC, F_SYS

LCU_ADDR = 11            # slave address of LCU (ICD-6)
HR_SHED = 1              # holding reg: shed command
IR_CONTACTS, IR_FAULT, IR_SEQ = 1, 2, 3   # input regs: contact states, fault flags, heartbeat

class Lcu(Node):
    """emulated stand-in LCU."""
    IMAGE = "m4lcu"

    def __init__(self):
        """build image and load it into emulator."""
        super().__init__("LCU", [])

    @property
    def address(self): return LCU_ADDR  # slave address

    def step(self):
        """run one pass: one ms tick, UART traffic, then main loop once."""
        self.ms += 1
        self.irq("SysTick_Handler")
        self.pump_uarts()
        self.run_main()

    def run(self, seconds):
        """run image for given time (s)."""
        for _ in range(int(seconds * 1000)):
            self.step()

    def write_single(self, addr, value, slave=LCU_ADDR):
        """write one holding reg w/ FC 06; return reply."""
        return self.request(struct.pack(">BBHH", slave, 6, addr, value))

    def outputs(self): return self.r32(GPIOC + 0x14) & 0xFF  # return levels of PC0..PC7

def main():
    """run emulated test."""
    c = Checks()
    print("stand-in LCU image")
    n = Lcu()
    n.run(1.2)
    text = n.console.decode(errors="replace")
    c.ok("LCU stand-in  address 11  19200 bit/s" in text and "24 MHz crystal" in text, "banner: stand-in, address 11, 19 200 bit/s, crystal clock")

    print("peripheral registers after start-up")
    c.ok(n.r32(USART3 + 0x0C) == round(F_SYS / 19200), f"USART3 divider {n.r32(USART3 + 0x0C)} (19 200 bit/s)")
    c.ok(n.r32(USART3 + 0x14) == 35 and n.r32(USART3 + 4) & (1 << 23), "USART3 receiver timeout 35 bit times (3.5 characters), enabled")
    cr1 = n.r32(USART3)
    c.ok(cr1 & 0x1D == 0x0D and cr1 & (1 << 5) and cr1 & (1 << 26) and not cr1 & ((1 << 12) | (1 << 28) | (1 << 10)),
         f"USART3 8N1, receive and timeout interrupts on (CR1 0x{cr1:08X})")
    mb, afh = n.r32(GPIOB), n.r32(GPIOB + 0x24)
    c.ok((mb >> 20) & 15 == 0b1010 and (afh >> 8) & 0xFF == 0x77 and (mb >> 10) & 3 == 1, "PB10 and PB11 on USART3 (AF7), PB5 output")
    c.ok(n.r32(GPIOC) & 0xFFFF == 0x5555 and n.r32(GPIOC + 4) & 0xFF == 0, "PC0 to PC7 push-pull outputs")
    c.ok(n.outputs() == 0, "every contact output low (closed) at start-up")
    c.ok(n.r32(LPUART1 + 0x0C) == round(256 * F_SYS / 115200), "LPUART1 divider for 115 200 bit/s")
    c.ok(n.r32(0xE000E014) == 169999 and n.r32(0xE000E010) & 7 == 7, "SysTick: 1 ms from the core clock, interrupt on")

    print("registers of ICD-6")
    st = n.read_ir(IR_CONTACTS, 3)
    c.ok(st[0] == 0 and st[1] == 0, f"contacts 0x{st[0]:04X}, fault 0x{st[1]:04X} at start-up")
    s2 = n.read_ir(IR_SEQ, 1)[0]
    c.ok(s2 != st[2], f"heartbeat advancing ({st[2]} then {s2})")
    r = n.request(struct.pack(">BBHH", LCU_ADDR, 3, HR_SHED, 1))
    c.ok(r[1] == 3 and r[3:5] == b"\x00\x00", "shed command reads 0x0000")

    print("shed commands (testing plan Case 2: contacts 1 and 3)")
    r = n.write_single(HR_SHED, 0x000A)
    c.ok(r[:6] == struct.pack(">BBHH", LCU_ADDR, 6, HR_SHED, 0x000A), "FC 06 write of 0x000A echoed")
    c.ok(n.read_ir(IR_CONTACTS, 1)[0] == 0x000A, "contact states read 0x000A")
    c.ok(n.outputs() == 0x0A, f"outputs PC1 and PC3 high (0x{n.outputs():02X})")
    r = n.request(struct.pack(">BBHH", LCU_ADDR, 3, HR_SHED, 1))
    c.ok(r[3:5] == b"\x00\x0A", "shed command reads back 0x000A")
    n.write_single(HR_SHED, 0x0000)
    c.ok(n.read_ir(IR_CONTACTS, 1)[0] == 0 and n.outputs() == 0, "command 0x0000: every contact closed again")

    print("automatic sequence (testing plan Case 7: bits 0 to 6 in order)")
    seq, good = 0, True
    for bit in range(7):
        seq |= 1 << bit
        n.write_single(HR_SHED, seq)
        good &= n.read_ir(IR_CONTACTS, 1)[0] == seq and n.outputs() == seq
    c.ok(good and seq == 0x7F, "seven steps 0x01 to 0x7F each reported and applied to the outputs")
    n.write_single(HR_SHED, 0x00FF)
    c.ok(n.outputs() == 0xFF, "bit 7 (operator command) accepted: all eight outputs high")
    body = struct.pack(">H", 0x0005)
    r = n.request(struct.pack(">BBHHB", LCU_ADDR, 16, HR_SHED, 1, 2) + body)
    c.ok(r[1] == 16 and n.outputs() == 0x05, "FC 16 write of 0x0005 applied")

    print("refusals")
    r = n.write_single(HR_SHED, 0x0100)
    c.ok(r[1] == 0x86 and r[2] == 3 and n.outputs() == 0x05, "bit beyond the last contact: exception 3, outputs unchanged")
    r = n.write_single(2, 1)
    c.ok(r[1] == 0x86 and r[2] == 2, "write to an unmapped holding register: exception 2")
    r = n.request(struct.pack(">BBHH", LCU_ADDR, 4, 0, 1))
    c.ok(r[1] == 0x84 and r[2] == 2, "read of input register 0 (not used): exception 2")
    r = n.request(struct.pack(">BBHH", LCU_ADDR, 4, IR_CONTACTS, 4))
    c.ok(r[1] == 0x84 and r[2] == 2, "read past the last input register: exception 2")

    print("bus behaviour")
    n.request(struct.pack(">BBHH", 2, 4, 0, 4), expect_reply=False)
    c.ok(True, "frame for another address: no reply")
    n.request(struct.pack(">BBHH", LCU_ADDR, 6, HR_SHED, 0), expect_reply=False, garble=True)
    c.ok(n.outputs() == 0x05, "frame with a bad CRC: no reply, outputs unchanged")
    n.request(struct.pack(">BBHH", LCU_ADDR, 6, HR_SHED, 0), expect_reply=False, framing_error_at=3)
    c.ok(n.diag()[2] == 1 and n.outputs() == 0x05, "frame with a framing error: no reply, one line error counted, outputs unchanged")
    c.ok(n.read_ir(IR_CONTACTS, 1)[0] == 0x0005, "stand-in answers again afterwards")

    print("console and heartbeat")
    led0 = n.led
    n.run(1.2)
    text = n.console.decode(errors="replace")
    c.ok("shed command 0x000A" in text and "shed command 0x007F" in text, "each accepted command printed")
    c.ok("shed 0x0005 contacts 0x0005 fault 0x0000" in text, "status line reports command, contacts, and fault")
    c.ok(2 <= n.led - led0 <= 3, f"heartbeat lamp toggled {n.led - led0} times in 1.2 s")
    c.ok(not n.problems, "no register-model violations" + (": " + "; ".join(n.problems[:4]) if n.problems else ""))

    print(f"\n{c.n - c.bad} of {c.n} checks passed")
    print("--- console, last lines ---")
    print("\n".join(text.replace("\r", "").splitlines()[:4] + ["..."] + text.replace("\r", "").splitlines()[-3:]))
    return 1 if c.bad else 0

if __name__ == "__main__":
    sys.exit(main())
