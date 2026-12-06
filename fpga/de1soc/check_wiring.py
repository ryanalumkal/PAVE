#!/usr/bin/env python3
# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""Check the ESP32-S3 <-> DE1-SoC JP1 wiring, one wire at a time.

Uses the JTAG host (jtag_test.py) and the ESP32 (over its USB serial port,
running MicroPython) together:

  1. Passive: every ESP32 pin is an input. Chip A toggles each FPGA output on
     the header (A_UO0-2, SDA, MISO) over JTAG, and the ESP32 reads all of its
     pins, so we learn which ESP32 pin each FPGA output really lands on.
  2. Active, only if 1 is clean (no FPGA output on a pin the ESP32 drives):
     the ESP32 drives its outputs and each one is confirmed at the FPGA.

    fpga/de1soc/check_wiring.py [/dev/ttyACM0]

Needs mpremote (pip install mpremote) and the rig bitstream with the JTAG host.
"""

import os
import sys
import time

from mpremote.transport_serial import SerialTransport

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import jtag_test as J  # noqa: E402

P = J.P

# ESP32-S3 GPIO per signal (host/esp32/rig_test.py)
ESP = {"SCK": 12, "MOSI": 11, "MISO": 13, "CS_A": 10, "CS_B": 9, "LINK0": 4, "LINK1": 5,
       "UI0": 6, "UI1": 7, "UI2": 15, "UO0": 16, "UO1": 17, "UO2": 18, "SDA": 8}
FPGA_OUTPUTS = ["MISO", "UO0", "UO1", "UO2", "SDA"]
JP1 = {"SCK": 1, "MOSI": 2, "MISO": 3, "CS_A": 4, "CS_B": 5, "LINK0": 6, "LINK1": 7, "UI0": 8,
       "UI1": 9, "UI2": 10, "UO0": 13, "UO1": 14, "UO2": 15, "SDA": 16}

ESP_HELPERS = """
from machine import Pin, SPI
PINS = %r
def rd():
    # Pull-downs show a floating (unwired) pin as a constant 0. SDA is open drain,
    # so it is read with a pull-up instead: the external one is checked separately.
    out = {}
    for n, p in PINS.items():
        Pin(p, Pin.IN, Pin.PULL_UP if n == "SDA" else Pin.PULL_DOWN)
    for n, p in PINS.items():
        out[n] = Pin(p).value()
    return out
def adc_mv(n):
    # Pin voltage with the ESP32's ~45 kOhm pull-up on (ADC, 0-950 mV range)
    from machine import ADC
    a = ADC(Pin(PINS[n]), atten=ADC.ATTN_0DB)
    Pin(PINS[n], Pin.IN, Pin.PULL_UP)
    import time; time.sleep_ms(5)
    v = sorted(a.read_uv() for _ in range(64))
    Pin(PINS[n], Pin.IN)
    return v[32] // 1000
def pulled_up(n):
    # 4.7 kOhm to 3.3 V beats the ESP32's ~45 kOhm pull-down; the FPGA's weak pull-up doesn't
    p = Pin(PINS[n], Pin.IN, Pin.PULL_DOWN)
    import time; time.sleep_ms(5)
    v = p.value(); Pin(PINS[n], Pin.IN)
    return v
def inputs():
    for p in PINS.values():
        Pin(p, Pin.IN)
def drive(**kw):
    for n, v in kw.items():
        Pin(PINS[n], Pin.OUT, value=v)
""" % ESP


class Esp:
    def __init__(self, port):
        self.t = SerialTransport(port, baudrate=115200)
        self.t.enter_raw_repl()
        self.run(ESP_HELPERS)

    def run(self, code):
        return self.t.exec(code).decode().strip()

    def read(self):
        return eval(self.run("print(rd())"))

    def close(self):
        try:
            self.run("inputs()")
            self.t.exit_raw_repl()
        finally:
            self.t.close()


results = []


def report(ok, what):
    results.append(ok)
    print("  %-4s %s" % ("OK" if ok else "FAIL", what))


def wire(name):
    return "%s (ESP32 GPIO %d -> JP1 pin %d)" % (name, ESP[name], JP1[name])


def phase1(rig, esp):
    """Toggle each FPGA output over JTAG; see which ESP32 pins follow."""
    print("Phase 1: FPGA outputs -> ESP32 (ESP32 pins all inputs)")
    esp.run("inputs()")
    rig.fresh()
    a = rig.a
    states, expect = [], []

    def snap(levels):
        time.sleep(0.01)
        states.append(esp.read())
        expect.append(levels)

    for pat in (0b000, 0b001, 0b010, 0b100, 0b111):  # A_UO[2:0], SDA released
        a.load([P.set_(P.PINS, pat), P.jmp(1)])
        snap({"UO0": pat & 1, "UO1": pat >> 1 & 1, "UO2": pat >> 2 & 1, "SDA": None, "MISO": 0})
    a.load([P.set_(P.PINS, 0b110), P.jmp(1)])  # pin 0 low, open drain off: UO0 low, SDA released
    snap({"UO0": 0, "UO1": 1, "UO2": 1, "SDA": 1, "MISO": 0})
    a.load([P.set_(P.PINS, 0b110), P.set_(P.PINDIRS, 1), P.jmp(2)])  # pin 0 low: pulls SDA low
    snap({"UO0": 0, "UO1": 1, "UO2": 1, "SDA": 0, "MISO": 0})
    a.load([P.set_(P.PINS, 0b111), P.set_(P.PINDIRS, 1), P.jmp(2)])  # SDA released
    snap({"UO0": 1, "UO1": 1, "UO2": 1, "SDA": 1, "MISO": 0})
    # MISO: chip A running, CS_A held low with SCK idle -> MISO = status bit 7 = 1
    rig.stp.run("src %d" % (J.IDLE & ~(1 << J.CS_A)))
    snap({"UO0": 1, "UO1": 1, "UO2": 1, "SDA": 1, "MISO": 1})
    rig.stp.run("src %d" % J.IDLE)
    snap({"UO0": 1, "UO1": 1, "UO2": 1, "SDA": 1, "MISO": 0})
    pullups = {n: esp.run("print(pulled_up(%r))" % n) == "1" for n in ("SDA", "UI1")}
    # 1 kOhm in series on A_UO1: with chip A driving it low, the ESP32's pull-up and
    # the resistor divide 3.3 V to ~70 mV; a direct wire (A_UO0) stays within a few mV
    a.load([P.set_(P.PINS, 0), P.jmp(1)])
    time.sleep(0.01)
    direct_mv, series_mv = (int(esp.run("print(adc_mv(%r))" % n)) for n in ("UO0", "UO1"))

    clean = True
    for sig in FPGA_OUTPUTS:
        want = [e[sig] for e in expect]
        followers = [n for n in ESP if all(w is None or s[n] == w for s, w in zip(states, want))
                     and len({s[n] for s, w in zip(states, want) if w is not None}) > 1]
        if followers == [sig]:
            report(True, wire(sig))
        else:
            clean = False
            report(False, "%s: expected on ESP32 GPIO %d, seen on %s" % (
                wire(sig), ESP[sig], ", ".join("GPIO %d (%s)" % (ESP[n], n) for n in followers) or "no pin"))
            print("       want %s" % "".join("-" if w is None else str(w) for w in want))
            print("       GPIO %-2d %s" % (ESP[sig], "".join(str(st[sig]) for st in states)))
    # Missing pull-ups don't block phase 2 (nothing contends), but I2C needs them
    report(pullups["SDA"], "4.7 kOhm pull-up on SDA (JP1 pin 16) to 3.3 V")
    report(pullups["UI1"], "4.7 kOhm pull-up on A_UI1 (JP1 pin 9) to 3.3 V")
    report(30 <= series_mv - direct_mv <= 200,
           "1 kOhm in series on A_UO1 (JP1 pin 14): %d mV vs %d mV on a direct wire (~%.1f kOhm)"
           % (series_mv, direct_mv, 45 * series_mv / max(1, 3300 - series_mv)))
    return clean


def phase2(rig, esp):
    print("Phase 2: ESP32 outputs -> FPGA")
    rig.fresh()
    a, b = rig.a, rig.b
    mirror = [P.mov(P.PINS, P.PINS), P.jmp(0)]  # uo_out = ui_in (2 cycles late)
    a.load(mirror)
    b.load(mirror)

    # A_UI0-2 through chip A's mirror: seen on the probes and back on A_UO0-2
    esp.run("drive(CS_A=1, CS_B=1, SCK=0, MOSI=0, LINK0=0, LINK1=0)")
    bad = set()
    for pat in (0b001, 0b010, 0b100, 0b000, 0b111):
        esp.run("drive(UI0=%d, UI1=%d, UI2=%d)" % (pat & 1, pat >> 1 & 1, pat >> 2 & 1))
        time.sleep(0.01)
        got = rig.probe()["a_uo"] & 7
        for i in range(3):
            if (got >> i & 1) != (pat >> i & 1):
                bad.add(i)
    for i in range(3):
        report(i not in bad, wire("UI%d" % i))

    # LINK0/LINK1 from the header (JTAG host off): chip B mirrors what the link feeds it
    esp.run("drive(UI0=1, UI1=1, UI2=1)")
    rig.stp.run("src %d" % 0x0C)  # jtag_en off: header SPI/CS/link pins take over
    link_ok = {}
    for link, want in ((0, 0x0), (1, 0x2), (2, 0x1), (3, 0x7)):
        esp.run("drive(LINK0=%d, LINK1=%d)" % (link & 1, link >> 1))
        time.sleep(0.01)
        link_ok[link] = (rig.probe()["b_uo"] & 7) == want
    report(link_ok[0] and link_ok[1], wire("LINK0"))
    report(link_ok[0] and link_ok[2], wire("LINK1"))
    report(link_ok[3], "LINK0 + LINK1 together (link 3)")
    esp.run("drive(LINK0=0, LINK1=0)")

    # Host SPI: STATUS on each chip (both running), then halt B only
    esp.run("""
spi = SPI(2, baudrate=100000, polarity=0, phase=0, sck=Pin(PINS['SCK']), mosi=Pin(PINS['MOSI']), miso=Pin(PINS['MISO']))
def xfer(cs, data):
    rx = bytearray(len(data)); Pin(PINS[cs]).value(0); spi.write_readinto(bytes(data), rx); Pin(PINS[cs]).value(1); return list(rx)
""")
    st_a = eval(esp.run("print(xfer('CS_A', [0x00]))"))[0]
    st_b = eval(esp.run("print(xfer('CS_B', [0x00]))"))[0]
    esp.run("xfer('CS_B', [0x40])")  # CTRL: halt chip B
    st_a2 = eval(esp.run("print(xfer('CS_A', [0x00]))"))[0]
    st_b2 = eval(esp.run("print(xfer('CS_B', [0x00]))"))[0]
    running = P.STATUS_AFTER_RESET | P.ST_RUNNING
    spi_ok = st_a == running and st_b == running
    report(spi_ok, "%s, %s, %s: STATUS reads 0x%02x / 0x%02x (want 0x%02x)" % (
        wire("SCK"), wire("MOSI"), wire("MISO"), st_a, st_b, running))
    probes = rig.probe()
    report(spi_ok and st_a2 == running and not probes["b_running"], wire("CS_A"))
    report(spi_ok and st_b2 == P.STATUS_AFTER_RESET and probes["a_running"], wire("CS_B"))
    esp.run("spi.deinit()")

    # SDA: the ESP32 pulls the line low; the FPGA sees it
    esp.run("Pin(PINS['SDA'], Pin.OPEN_DRAIN, value=0)")
    time.sleep(0.01)
    low = rig.probe()["sda"]
    esp.run("Pin(PINS['SDA'], Pin.IN)")
    time.sleep(0.01)
    high = rig.probe()["sda"]
    report(low == 0 and high == 1, wire("SDA") + " driven by the ESP32")


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
    rig = J.Rig()
    esp = Esp(port)
    try:
        if phase1(rig, esp):
            phase2(rig, esp)
        else:
            print("Phase 2 skipped: fix the wiring above first (the ESP32 would drive an FPGA output)")
    finally:
        esp.close()
        rig.fresh()
        rig.stp.run("src %d" % 0x0C)
        rig.stp.close()
    print("%d OK, %d FAIL" % (results.count(True), results.count(False)))
    return 0 if all(results) else 1


if __name__ == "__main__":
    sys.exit(main())
