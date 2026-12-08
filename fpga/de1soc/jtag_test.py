#!/usr/bin/env python3
# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""Hardware tests on the DE1-SoC rig over JTAG, with nothing on the GPIO header.

The rig's In-System Sources and Probes block (HOST, in de1soc_top.v) lets the PC
take the SPI host's place: this script bit-bangs SPI through the sources, picks
the chip-to-chip link, and reads both chips' output pins through the probes. It
runs Quartus's quartus_stp as a Tcl shell and talks to it over a pipe.

    fpga/de1soc/build_wsl.sh && fpga/de1soc/build_wsl.sh program
    fpga/de1soc/jtag_test.py

Works from WSL (through /init + cmd.exe, like build_wsl.sh) or on a machine
with quartus_stp on the PATH (set QUARTUS_STP to override). Any SW[1:0] clock
setting works: the protocol timing is counted in state machine cycles.
"""

import os
import subprocess
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "host"))
import canpio as C  # noqa: E402
import ethpio as E  # noqa: E402
import jtagpio as J  # noqa: E402
import pioemu as P  # noqa: E402
import ps2pio as K  # noqa: E402
import swdpio as S  # noqa: E402
import usbls as U  # noqa: E402
import usbpio as UP  # noqa: E402

LINK_NONE, LINK_I2C, LINK_UART, LINK_SPI = 0, 1, 2, 3
CS_A, CS_B = 2, 3  # source bits
JTAG_EN, RESET, USB_BUS = 1 << 6, 1 << 7, 1 << 8
IDLE = JTAG_EN | (1 << CS_A) | (1 << CS_B)  # JTAG host on, both CS_N high, SCK low

TCL = r"""
set hw [lindex [get_hardware_names] 0]
set dev ""
foreach d [get_device_names -hardware_name $hw] { if {[string match "*5CSE*" $d]} { set dev $d } }
start_insystem_source_probe -hardware_name $hw -device_name $dev
set S 0x0C
proc src {v} {
    global S
    set S $v
    write_source_data -instance_index 0 -value_in_hex -value [format %03X $v]
}
proc probe {} { return [expr 0x[read_probe_data -instance_index 0 -value_in_hex]] }
# One CS_N-low SPI mode 0 transaction on the chip whose CS_N is source bit cs.
proc spi_xfer {cs bytes} {
    global S
    set base [expr {($S & ~0x0F) | 0x0C}]
    set low  [expr {$base & ~(1 << $cs)}]
    src $low
    set rx {}
    foreach byte $bytes {
        set r 0
        for {set i 7} {$i >= 0} {incr i -1} {
            set v [expr {$low | ((($byte >> $i) & 1) << 1)}]
            src $v
            set r [expr {($r << 1) | (([probe] >> 16) & 1)}]
            src [expr {$v | 1}]
        }
        lappend rx $r
    }
    src $low
    src $base
    return $rx
}
"""


class Stp:
    """quartus_stp -s as a Tcl shell over a pipe."""

    def __init__(self):
        stp = os.environ.get("QUARTUS_STP")
        if stp:
            cmd = [stp, "-s"]
        elif os.path.exists("/init") and os.path.exists("/mnt/c/Windows/System32/cmd.exe"):
            stp = stp or r"C:\intelFPGA_lite\20.1\quartus\bin64\quartus_stp.exe"
            cmd = ["/init", "/mnt/c/Windows/System32/cmd.exe", "/c", stp + " -s"]
        else:
            cmd = ["quartus_stp", "-s"]
        self.p = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  stderr=subprocess.STDOUT, text=True, bufsize=1,
                                  cwd="/mnt/c" if cmd[0] == "/init" else None)
        self.n = 0
        self.run(TCL)

    def run(self, script):
        """Evaluate Tcl (braces balanced) at global level; returns its result or
        raises with the Tcl error."""
        self.n += 1
        tag = "@@%d@@" % self.n
        self.p.stdin.write('if {[catch {%s} r]} {puts "%s ERR $r"} else {puts "%s OK $r"}\n'
                           % (script, tag, tag))
        self.p.stdin.flush()
        log = []
        while True:
            line = self.p.stdout.readline()
            if not line:
                raise RuntimeError("quartus_stp exited:\n" + "".join(log[-20:]))
            line = line.replace("\r", "")
            i = line.find(tag)
            if i < 0 or 'puts "' in line:  # not ours, or the shell echoing the command
                log.append(line)
                continue
            status, _, result = line[i + len(tag) + 1:].rstrip("\n").partition(" ")
            if status == "ERR":
                raise RuntimeError("Tcl error: %s\n%s" % (result, "".join(log[-10:])))
            return result

    def close(self):
        try:
            self.run("end_insystem_source_probe")
            self.p.stdin.write("exit\n")
            self.p.stdin.flush()
        except Exception:
            pass
        self.p.wait(timeout=30)


class JtagHost:
    """The PioHost interface (host/esp32/pio_host.py) over the JTAG sources."""

    def __init__(self, stp, cs):
        self.stp, self.cs = stp, cs

    def xfer(self, data):
        return [int(b) for b in self.stp.run("spi_xfer %d {%s}" % (self.cs, " ".join(str(d & 0xFF) for d in data))).split()]

    def status(self):
        return self.xfer(P.cmd_status())[0]

    def ctrl(self, bits):
        return self.xfer(P.cmd_ctrl(bits))[0]

    def write_imem(self, addr, words):
        return self.xfer(P.cmd_write_imem(addr, words))[0]

    def clkdiv(self, divisor):
        return self.xfer(P.cmd_clkdiv(divisor))[0]

    def write_tx(self, data):
        return self.xfer(P.cmd_write_tx(data))[0]

    def read_rx(self, n):
        return self.xfer(P.cmd_read_rx(n))[1:]

    def select(self, mask):
        """Send later per-state-machine commands to P.SM0, P.SM1 or P.SM_BOTH."""
        return self.xfer(P.cmd_select(mask))[0]

    def reset(self):
        self.ctrl(P.CTRL_SM_RST | P.CTRL_FIFO_CLR)
        self.status()

    def load(self, program):
        """Write the program (unused words are never reached, so not padded) and run it."""
        self.write_imem(0, program)
        self.ctrl(P.CTRL_SM_RST | P.CTRL_RUN)

    def stream(self, tx=(), n_rx=0, timeout_s=30):
        tx, rx = list(tx), []
        start = time.monotonic()
        while tx or len(rx) < n_rx:
            if time.monotonic() - start > timeout_s:
                raise TimeoutError("%d TX bytes unsent, %d/%d RX bytes" % (len(tx), len(rx), n_rx))
            st = self.status()
            if st & (P.ST_TX_OVF | P.ST_RX_UDF):
                raise RuntimeError("FIFO error, status 0x%02x" % st)
            if tx and not st & P.ST_TX_FULL:
                n = min(len(tx), P.FIFO_DEPTH if st & P.ST_TX_EMPTY else 1)
                self.write_tx(tx[:n])
                tx = tx[n:]
            if len(rx) < n_rx and not st & P.ST_RX_EMPTY:
                rx += self.read_rx(1)
        return rx

    def preload(self, frame):
        self.ctrl(0)
        self.write_tx(frame[: P.FIFO_DEPTH])
        self.ctrl(P.CTRL_RUN)
        return frame[P.FIFO_DEPTH:]

    def i2c_transaction(self, writes=(), reads=0):
        frame, n_rx = P.i2c_frame(writes, reads)
        rx = self.stream(self.preload(frame), n_rx)
        return P.i2c_decode(rx, len(writes), reads)

    def spi_transfer(self, data):
        return self.stream(self.preload(P.spi_frame(data)), len(data))


class Rig:
    def __init__(self):
        self.stp = Stp()
        self.a = JtagHost(self.stp, CS_A)
        self.b = JtagHost(self.stp, CS_B)

    def probe(self):
        p = int(self.stp.run("probe"))
        return {
            "a_uo": p & 0xFF, "b_uo": (p >> 8) & 0xFF, "miso": (p >> 16) & 1, "sda": (p >> 17) & 1,
            "a_running": (p >> 20) & 1, "b_running": (p >> 23) & 1, "sw": (p >> 24) & 3, "rst_n": (p >> 26) & 1,
        }

    def fresh(self, link=LINK_NONE, usb=False):
        """Reset both chips (the JTAG reset source), JTAG host in charge, link set,
        and (usb) both chips on the rig's internal USB bus."""
        extra = (link << 4) | (USB_BUS if usb else 0)
        self.stp.run("src %d" % (IDLE | RESET | extra))
        time.sleep(0.05)
        self.stp.run("src %d" % (IDLE | extra))
        time.sleep(0.05)


def check(cond, what):
    if not cond:
        raise AssertionError(what)


ADDR = 0x52


def test_reset_state(rig):
    rig.fresh()
    p = rig.probe()
    check(p["rst_n"] == 1, "rig still in reset")
    check(p["a_uo"] == 0xFF and p["b_uo"] == 0xFF, "pins reset high: A 0x%02x B 0x%02x" % (p["a_uo"], p["b_uo"]))
    check(not p["a_running"] and not p["b_running"], "both chips halted")
    check(p["sda"] == 1, "SDA idles high")


def test_status(rig):
    rig.fresh()
    for name, chip in (("A", rig.a), ("B", rig.b)):
        st = chip.status()
        check(st == P.STATUS_AFTER_RESET, "chip %s status 0x%02x" % (name, st))
    rig.a.ctrl(P.CTRL_RUN)
    p = rig.probe()
    check(p["a_running"] and not p["b_running"], "only chip A runs")


def test_uart_loopback(rig):
    rig.fresh(LINK_UART)
    rig.a.load(P.UART_TX)
    rig.b.load(P.UART_RX)
    data = [0x48, 0x65, 0x00, 0xFF]
    rig.a.stream(data)
    got = rig.b.stream(n_rx=len(data))
    check(got == data, "B received %r" % got)


def test_spi_loopback(rig):
    rig.fresh(LINK_SPI)
    rig.a.load(P.SPI_CONTROLLER)
    rig.b.load(P.SPI_TARGET)
    rig.b.write_tx([0x11, 0x22, 0x33])
    got = rig.a.spi_transfer([0xCA, 0xFE, 0x99])
    check(got == [0x11, 0x22, 0x33], "controller read %r" % got)
    got = rig.b.stream(n_rx=3)
    check(got == [0xCA, 0xFE, 0x99], "target received %r" % got)


def test_i2c_loopback(rig):
    """Two transactions back to back: the target finds each STOP itself."""
    rig.fresh(LINK_I2C)
    rig.a.load(P.I2C_CONTROLLER)
    rig.b.load(P.I2C_TARGET)
    for writes in ([ADDR << 1, 0x10], [ADDR << 1, 0x9C]):
        acks, _ = rig.a.i2c_transaction(writes)
        check(acks == [True] * len(writes), "ACKs %r" % acks)
        got = rig.b.stream(n_rx=len(writes))
        check(got == writes, "target received %r" % got)
    check(rig.probe()["sda"] == 1, "SDA released after STOP")


def test_jmp_pin_upper_imem(rig):
    """A program in words 20-24 (WRITE_IMEM 0x5a) follows chip B's pin 0 with JMP PIN0."""
    rig.fresh(LINK_SPI)  # chip A ui_in[0] = chip B uo_out[0]
    rig.a.write_imem(20, [
        P.jmp(23, P.PIN0),       # 20
        P.set_(P.PINS, 0x01),    # 21: pin low
        P.jmp(20),               # 22
        P.set_(P.PINS, 0x02),    # 23: pin high
        P.jmp(20),               # 24
    ])
    rig.a.write_imem(0, [P.jmp(20)])
    rig.a.ctrl(P.CTRL_SM_RST | P.CTRL_RUN)
    for level in (0, 1, 0):
        rig.b.load([P.set_(P.PINS, level), P.jmp(1)])
        a_uo = rig.probe()["a_uo"]
        check(a_uo == (0x02 if level else 0x01), "B pin 0 = %d, A pins 0x%02x" % (level, a_uo))


def test_two_sm_uarts(rig):
    """Two UARTs per chip, on the SPI link's A->B wires: chip A sends on pin 0
    (SM0) and pin 2 (SM1, pin base 2, its own IMEM bank); chip B receives on
    both, SM1 sharing SM0's copy of UART_RX. All four state machines start
    together and the two byte streams stay apart."""
    rig.fresh(LINK_SPI)  # b.ui[2:0] <- a.uo[2:0]
    a, b = rig.a, rig.b
    a.write_imem(0, P.UART_TX)              # SM0, bank 0
    a.select(P.SM1)
    a.write_imem(0, P.UART_TX)              # SM1, bank 1
    a.xfer(P.cmd_smcfg(base=2, bank=1))
    a.xfer(P.cmd_owner(1 << 2))
    b.write_imem(0, P.UART_RX)
    b.select(P.SM1)
    b.xfer(P.cmd_smcfg(base=2, bank=0))     # SM1 runs bank 0 too

    d0, d1 = [0x48, 0x69, 0x00, 0xFF, 0x5A], [0x0F, 0xA5, 0x33, 0x80, 0x01]
    b.select(P.SM_BOTH)
    b.ctrl(P.CTRL_SM_RST | P.CTRL_RUN)
    a.select(P.SM0)
    a.write_tx(d0)
    a.select(P.SM1)
    a.write_tx(d1)
    a.select(P.SM_BOTH)
    a.ctrl(P.CTRL_SM_RST | P.CTRL_RUN)      # both transmitters start on one clock

    got = {}
    for mask in (P.SM0, P.SM1):
        b.select(mask)
        got[mask] = b.stream(n_rx=len(d0))
        st = b.status()
        check(st & P.ST_RUNNING and st & P.ST_RX_EMPTY, "chip B SM%d status 0x%02x" % (mask - 1, st))
    check(got[P.SM0] == d0, "pin 0 UART received %r" % got[P.SM0])
    check(got[P.SM1] == d1, "pin 2 UART received %r" % got[P.SM1])
    a.select(P.SM0)
    b.select(P.SM0)


def test_two_sm_irq(rig):
    """IRQ flags between state machines: on chip A, SM0 raises IRQ 0 on each
    rising edge of its pin 0 (chip B's pin 0) and waits until it is taken; SM1
    (pins 4-7) takes each one with WAIT 1 IRQ and shows a count on uo_out[7:4].
    The count must go up by exactly one per edge."""
    rig.fresh(LINK_SPI)  # a.ui[0] <- b.uo[0]
    a, b = rig.a, rig.b
    b.load([P.set_(P.PINS, 0), P.jmp(1)])
    a.write_imem(0, [
        P.wait(1, 0),
        P.irq(0),
        P.wait_irq(0, 0),       # until SM1 has taken it
        P.wait(0, 0),
        P.jmp(0),
    ])
    a.select(P.SM1)
    a.write_imem(0, [
        P.set_(P.X, 31),
        P.wait_irq(1, 0),
        P.jmp(3, P.X_DEC),
        P.mov(P.PINS, P.X, P.MOV_INVERT),   # count = 31 - X on SM1 pins 0-3
        P.jmp(1),
    ])
    a.xfer(P.cmd_smcfg(base=4, bank=1))
    a.xfer(P.cmd_owner(0xF0))
    a.select(P.SM_BOTH)
    a.ctrl(P.CTRL_SM_RST | P.CTRL_RUN)
    a.select(P.SM0)
    check(rig.probe()["a_uo"] >> 4 == 0xF, "SM1 pins should still be at reset (high)")
    for n in range(1, 6):
        b.load([P.set_(P.PINS, 1), P.jmp(1)])
        b.load([P.set_(P.PINS, 0), P.jmp(1)])
        a_uo = rig.probe()["a_uo"]
        check(a_uo >> 4 == n, "after %d edges SM1 counted %d (A pins 0x%02x)" % (n, a_uo >> 4, a_uo))
        check(a_uo & 0x0F == 0x0F, "SM0's pins 0-3 changed: 0x%02x" % a_uo)


SM_HZ = {0: 1_000_000, 1: 5_000_000, 2: 12_500_000, 3: 25_000_000}


def test_usb_enumeration(rig):
    """USB as state machine programs (host/usbpio.py): chip A (USB host) runs a
    GET_DESCRIPTOR control read and SET_ADDRESS on chip B (USB device) over the
    rig's internal low-speed USB bus. Needs a state machine clock of 12.5 MHz or
    more (SW[1:0] = 10 or 11)."""
    sw = rig.probe()["sw"]
    if sw < 2:
        return "SKIP (USB needs SW[1:0] = 10 or 11)"
    rig.fresh(usb=True)
    host = lambda gen: UP.run(gen, rig.a.xfer)  # noqa: E731
    dev = lambda gen: UP.run(gen, rig.b.xfer)   # noqa: E731
    h, d = UP.Host(SM_HZ[sw]), UP.Device(SM_HZ[sw])
    dev(d.setup())
    host(h.setup())

    get_desc = U.setup_packet(0x80, U.GET_DESCRIPTOR, U.DESC_DEVICE << 8, 0, 8)
    res = host(h.transaction(U.token(U.PID_SETUP, 0, 0), U.data(U.PID_DATA0, get_desc)))
    check(res == (UP.RES_OK, U.handshake(U.PID_ACK)), "SETUP: %r" % (res,))
    rec = dev(d.received())
    check(rec and rec[0] == U.PID_SETUP and U.check(rec[2]) == (U.PID_DATA0, get_desc),
          "device got %r" % (rec,))
    dev(d.accept())

    res = host(h.transaction(U.token(U.PID_IN, 0, 0)))
    check(res == (UP.RES_OK, U.handshake(U.PID_NAK)), "IN before arming: %r" % (res,))
    desc = [0x12, 0x01, 0x10, 0x01, 0x00, 0x00, 0x00, 0x08]
    dev(d.arm(U.data(U.PID_DATA1, desc)))
    res, reply = host(h.transaction(U.token(U.PID_IN, 0, 0)))
    check(res == UP.RES_OK and U.check(reply) == (U.PID_DATA1, desc), "IN: %r %r" % (res, reply))
    check(dev(d.in_done()), "device IN not acknowledged")

    res = host(h.transaction(U.token(U.PID_OUT, 0, 0), U.data(U.PID_DATA1, [])))
    check(res == (UP.RES_OK, U.handshake(U.PID_ACK)), "status stage: %r" % (res,))
    dev(d.received())
    dev(d.accept())

    set_addr = U.setup_packet(0x00, U.SET_ADDRESS, 0x23)
    res = host(h.transaction(U.token(U.PID_SETUP, 0, 0), U.data(U.PID_DATA0, set_addr)))
    check(res == (UP.RES_OK, U.handshake(U.PID_ACK)), "SET_ADDRESS: %r" % (res,))
    dev(d.received())
    dev(d.accept())
    dev(d.arm(U.data(U.PID_DATA1, [])))
    res = host(h.transaction(U.token(U.PID_IN, 0, 0)))
    check(res == (UP.RES_OK, U.data(U.PID_DATA1, [])), "SET_ADDRESS status: %r" % (res,))
    dev(d.set_address(0x23))
    check(host(h.transaction(U.token(U.PID_IN, 0, 0)))[0] == UP.RES_TIMEOUT, "old address still answers")
    res = host(h.transaction(U.token(U.PID_IN, 0x23, 0)))
    check(res == (UP.RES_OK, U.handshake(U.PID_NAK)), "new address: %r" % (res,))


CAN_STUFFY = [0x00, 0xFF, 0x0F, 0xF0, 0x83, 0xE0, 0x7C, 0x1F]


def test_can_two_chips(rig):
    """CAN as state machine programs (host/canpio.py) on the shared SDA line
    (open drain on uio[7]): A to B and back, with an 8-byte frame full of stuff
    bits and a remote frame. 500 kbit/s, or 10 kbit/s below 12.5 MHz."""
    sw = rig.probe()["sw"]
    rate = 500_000 if sw >= 2 else 10_000
    rig.fresh()
    A = lambda gen: UP.run(gen, rig.a.xfer)  # noqa: E731
    B = lambda gen: UP.run(gen, rig.b.xfer)  # noqa: E731
    ca, cb = C.Can(SM_HZ[sw], rate), C.Can(SM_HZ[sw], rate)
    A(ca.setup())
    B(cb.setup())
    time.sleep(0.05)
    for tx, rx, ctx, crx, ident, data, rtr in (
            (A, B, ca, cb, 0x123, [1, 2, 3, 4], False),
            (B, A, cb, ca, 0x7FF, CAN_STUFFY, False),
            (A, B, ca, cb, 0x555, [], True)):
        check(tx(ctx.send(ident, data, rtr)) is True, "0x%03X not ACKed" % ident)
        got = rx(crx.received())
        check(got == [(ident, data, rtr)], "0x%03X received as %r" % (ident, got))
        check(tx(ctx.received()) == [], "own frame kept")


def test_can_arbitration(rig):
    """At 10 bit/s, slow enough for JTAG (a queue() takes about 0.3 s): A
    queues 0x245 while B's first frame is on the bus, and B queues 0x244 in the
    1.1 s idle gap after it, so both start together. B wins bit by bit; A backs
    off and follows."""
    sw = rig.probe()["sw"]
    rig.fresh()
    A = lambda gen: UP.run(gen, rig.a.xfer)  # noqa: E731
    B = lambda gen: UP.run(gen, rig.b.xfer)  # noqa: E731
    ca, cb = C.Can(SM_HZ[sw], 10), C.Can(SM_HZ[sw], 10)
    A(ca.setup())
    B(cb.setup())
    time.sleep(1.5)                                  # 11 bits: the bus is free
    check(B(cb.queue(0x400, [])), "queue B")
    time.sleep(0.5)
    check(A(ca.queue(0x245, [0xA])), "queue A")
    while B(cb.result()) is None:
        pass
    check(B(cb.queue(0x244, [0xB])), "queue B again")  # within the idle gap
    order, res = [], {}
    t0 = time.monotonic()
    while len(order) < 2:
        check(time.monotonic() - t0 < 40, "frames never went out: %r" % order)
        for name, run, drv in (("A", A, ca), ("B", B, cb)):
            if name not in res:
                r = run(drv.result())
                if r is not None:
                    res[name] = r
                    order.append(name)
    check(res == {"A": True, "B": True}, "ACKs: %r" % res)
    check(order == ["B", "A"], "finished in order %r: 0x244 must win" % order)
    got_a, got_b = A(ca.received()), B(cb.received())
    check(got_a == [(0x400, [], False), (0x244, [0xB], False)], "A got %r" % got_a)
    check(got_b == [(0x245, [0xA], False)], "B got %r (A must lose to 0x244)" % got_b)


def test_usb_and_can_together(rig):
    """One protocol per PIO block on both chips: USB in block 0 (A host, B
    device, on the internal USB bus) and CAN in block 1 (on the shared SDA
    line). The CAN frames arbitrate and go out during a USB transaction."""
    sw = rig.probe()["sw"]
    if sw < 2:
        return "SKIP (USB needs SW[1:0] = 10 or 11)"
    rig.fresh(usb=True)
    A = lambda gen: UP.run(gen, rig.a.xfer)  # noqa: E731
    B = lambda gen: UP.run(gen, rig.b.xfer)  # noqa: E731
    host, dev = UP.Host(SM_HZ[sw], block=0), UP.Device(SM_HZ[sw], block=0)
    can_a, can_b = C.Can(SM_HZ[sw], 500_000, block=1), C.Can(SM_HZ[sw], 500_000, block=1)

    def pins():
        yield P.cmd_pincfg(*UP.PIN_SETUP)
        yield P.cmd_owner(*P.owner_masks({0: 2, 1: 0, 2: 0, 3: 0}))
    B(dev.setup(pins=False))
    B(can_b.setup(pins=False))
    B(pins())
    A(host.setup(pins=False))
    A(can_a.setup(pins=False))
    A(pins())
    time.sleep(0.05)
    # B queues first while A's write is still on its way: whichever starts
    # first, both frames must get through
    check(B(can_b.queue(0x0AA, CAN_STUFFY)) and A(can_a.queue(0x123, [1, 2, 3])), "queue")
    get_desc = U.setup_packet(0x80, U.GET_DESCRIPTOR, U.DESC_DEVICE << 8, 0, 8)
    res = A(host.transaction(U.token(U.PID_SETUP, 0, 0), U.data(U.PID_DATA0, get_desc)))
    check(res == (UP.RES_OK, U.handshake(U.PID_ACK)), "USB SETUP: %r" % (res,))
    rec = B(dev.received())
    check(rec and rec[0] == U.PID_SETUP and U.check(rec[2]) == (U.PID_DATA0, get_desc), "USB received %r" % (rec,))
    for run, can in ((A, can_a), (B, can_b)):
        r = None
        for _ in range(50):
            r = run(can.result())
            if r is not None:
                break
        check(r is True, "CAN frame not ACKed: %r" % r)
    got_a, got_b = A(can_a.received()), B(can_b.received())
    check(got_a == [(0x0AA, CAN_STUFFY, False)], "A got %r" % got_a)
    check(got_b == [(0x123, [1, 2, 3], False)], "B got %r" % got_b)


def test_i2c_long_and_exact_bytes(rig):
    """I2C writes of 8 bytes (72 bits: a whole number of RX bytes) and 14
    bytes (more than the TX FIFO holds), back to back."""
    rig.fresh(LINK_I2C)
    rig.a.load(P.I2C_CONTROLLER)
    rig.b.load(P.I2C_TARGET)
    for writes in ([ADDR << 1] + list(range(1, 8)), [ADDR << 1] + [0xA5, 0x5A, 0x00, 0xFF] * 3 + [0x81]):
        acks, _ = rig.a.i2c_transaction(writes)
        check(acks == [True] * len(writes), "ACKs %r" % acks)
        got = rig.b.stream(n_rx=len(writes))
        check(got == writes, "target received %r" % got)
        check(rig.a.status() & P.ST_RX_EMPTY, "stray bytes left in the controller's RX FIFO")


UART_FORMATS = ["7N2", "9N1", "8E1", "7O1", "5N1.5", "9E2", "6M1", "8S2"]


def test_uart_formats(rig):
    """Chip A's transmitter to chip B's receiver for UART formats other than
    8N1 (host/pioemu.py uart_*_program()): data, parity and stop bits."""
    chars = [0x000, 0x1FF, 0x155, 0x0AA, 0x123, 0x081, 0x07E]
    for fmt in UART_FORMATS:
        rig.fresh(LINK_UART)
        rig.a.load(P.uart_tx_program(fmt))
        rig.b.load(P.uart_rx_program(fmt))
        data = P.uart_format(fmt)[0]
        sent = [c & ((1 << data) - 1) for c in chars]
        # preloaded: a 9-bit character's second byte is pulled mid-character,
        # long before this JTAG host could deliver it
        rig.a.stream(rig.a.preload(P.uart_tx_bytes(sent, fmt)))
        got = P.uart_rx_decode(rig.b.stream(n_rx=P.uart_rx_count(len(sent), fmt)), fmt)
        check(got == [(c, True, True) for c in sent], "%s: B received %r" % (fmt, got))


def test_jtag_two_chips(rig):
    """JTAG (host/jtagpio.py): chip A's controller (TCK = clk/20) drives chip
    B's TAP emulator on the SPI link: IDCODE, IR capture, a 16-bit DR both
    ways, and a scan through Pause-DR."""
    rig.fresh(LINK_SPI)
    A = lambda gen: P.run(gen, rig.a.xfer)  # noqa: E731
    B = lambda gen: P.run(gen, rig.b.xfer)  # noqa: E731
    tgt, ctl = J.Target(), J.Controller(div=2)
    B(tgt.setup())
    B(tgt.queue_dr([0x77, 0x04, 0xA0, 0x4B]))
    A(ctl.setup())
    A(ctl.reset())
    check(A(ctl.scan_dr(0, 32)) == 0x4BA00477, "IDCODE")
    check(A(ctl.scan_ir(0b1110, 4)) == 0b0001, "IR capture")
    B(tgt.queue_dr([0x3C, 0x5A]))
    got = A(ctl.scan_dr(0x9A55, 16))
    check(got == 0x5A3C, "DR out 0x%04x" % got)
    B(tgt.queue_dr([0xE1]))
    tms = [1, 0, 0] + [0, 0, 0, 1] + [0, 0, 1, 0] + [0, 0, 0, 1] + [1, 0]
    tdi = [0, 0, 0] + [1, 0, 1, 1] + [0, 0, 0, 0] + [0, 1, 1, 0] + [0, 0]
    tdo = A(ctl.clocks(tms, tdi))
    check(tdo[3:7] + tdo[11:15] == J.from_int(0xE1, 8), "Pause-DR scan out %r" % tdo)
    scans = B(tgt.scans([32, 4, 16, 8]))
    check(scans[1] == J.from_int(0b1110, 4) and scans[2] == J.from_int(0x9A55, 16)
          and scans[3] == [1, 0, 1, 1, 0, 1, 1, 0], "target received %r" % scans)


def test_swd_two_chips(rig):
    """SWD (host/swdpio.py): chip A's host (SWCLK = clk/20) and chip B's
    target on the I2C link: JTAG-to-SWD and line reset, a DP read, an AP
    write and an AP read, each checked at both ends."""
    rig.fresh(LINK_I2C)
    A = lambda gen: P.run(gen, rig.a.xfer)  # noqa: E731
    B = lambda gen: P.run(gen, rig.b.xfer)  # noqa: E731
    tgt, host = S.Target(), S.Host(div=2)
    B(tgt.setup())
    A(host.setup())
    A(host.line_reset(jtag_to_swd=True))
    B(tgt.queue_read(0x2BA01477))
    res = A(host.read(0, 0x0))
    check(res == (S.ACK_OK, 0x2BA01477, True), "IDCODE read %r" % (res,))
    check(A(host.write(1, 0x4, 0xA5A5F00F)) == S.ACK_OK, "AP write not ACKed")
    B(tgt.queue_read(0x0BADBEEF))
    res = A(host.read(1, 0xC))
    check(res == (S.ACK_OK, 0x0BADBEEF, True), "AP read %r" % (res,))
    got = B(tgt.requests(3))
    check(got == [(0, 1, 0x0, None, None), (1, 0, 0x4, 0xA5A5F00F, True), (1, 1, 0xC, None, None)],
          "target saw %r" % got)
    check(rig.probe()["sda"] == 1, "SWDIO released")


def test_ps2_two_chips(rig):
    """PS/2 (host/ps2pio.py) at a real 12.5 kHz clock: chip A as keyboard,
    chip B as host, on the I2C link (DATA shared, CLK from A's uo[1]). Scan
    codes to the host, then commands to the keyboard, each ACKed."""
    sw = rig.probe()["sw"]
    rig.fresh(LINK_I2C)
    A = lambda gen: P.run(gen, rig.a.xfer)  # noqa: E731
    B = lambda gen: P.run(gen, rig.b.xfer)  # noqa: E731
    kbd = K.Ps2(device=True, sm_hz=SM_HZ[sw], pad=False)
    host = K.Ps2(device=False, sm_hz=SM_HZ[sw], pad=False)
    A(kbd.setup())
    B(host.setup())
    A(kbd.send([0xAA, 0x1C, 0xF0, 0x1C]))
    got = B(host.receive(4))
    check(got == [(0xAA, True), (0x1C, True), (0xF0, True), (0x1C, True)],
          "host got %r (if nothing: chip A reads its CLK on A_UI1, which needs its pull-up)" % got)
    acks = B(host.send([0xFF, 0xED, 0x07]))
    check(acks == [True] * 3, "keyboard ACKs %r" % acks)
    got = A(kbd.receive(3))
    check(got == [(0xFF, True), (0xED, True), (0x07, True)], "keyboard got %r" % got)


def run_both(gen_a, xfer_a, gen_b, xfer_b):
    """Run two drivers' generators turn about (one SPI transaction each), so
    one host can feed chip A and drain chip B at the same time."""
    gens = [[gen_a, xfer_a, None, False, None], [gen_b, xfer_b, None, False, None]]
    for g in gens:
        g[2] = next(g[0])
    while not all(g[3] for g in gens):
        for g in gens:
            if g[3]:
                continue
            try:
                g[2] = g[0].send(g[1](g[2]))
            except StopIteration as e:
                g[3], g[4] = True, e.value
    return gens[0][4], gens[1][4]


def test_eth_two_chips(rig):
    """Manchester-coded Ethernet frames (host/ethpio.py), chip A to chip B on
    the UART link. A short frame at clk/20 per bit (1.25 Mbit/s at 25 MHz),
    queued whole since the TX FIFO empties long before this JTAG host could
    refill it, the same with a bad FCS, then a full 64-byte frame slowed to
    what this JTAG host can stream."""
    sw = rig.probe()["sw"]
    rig.fresh(LINK_UART)
    A = lambda gen: P.run(gen, rig.a.xfer)  # noqa: E731
    B = lambda gen: P.run(gen, rig.b.xfer)  # noqa: E731
    short = [0x81, 0x5A]  # with preamble, FCS, count and spare: 16 bytes, the whole TX FIFO
    fcs = E.crc32(short)
    short += [(fcs >> (8 * i)) & 0xFF for i in range(4)]
    tx, rx = E.Tx(h1=5, h2=5, div=2), E.Rx(div=1)
    A(tx.setup())
    B(rx.setup())
    A(tx.send(short))
    got = B(rx.receive())
    check(got == (short, True), "short frame: %r" % (got,))

    bad = list(short)
    bad[1] ^= 0x04
    A(tx.send(bad))
    got = B(rx.receive())
    check(got == (bad, False), "bad FCS must be reported: %r" % (got,))

    # Full frame: each TX byte costs about 4 JTAG transactions (status and
    # write for A, interleaved with B's reads), so give each bit 1.5 of them.
    t0 = time.monotonic()
    for _ in range(10):
        rig.a.status()
    bit_s = 1.5 * (time.monotonic() - t0) / 10
    slow = int(min(0x8000, max(1, SM_HZ[sw] * bit_s / 20)))
    if 20 * slow / SM_HZ[sw] < bit_s:
        return "SKIP (full frame: this JTAG host is too slow for SW[1:0] = %s)" % format(sw, "02b")
    tx, rx = E.Tx(h1=5, h2=5, div=2 * slow), E.Rx(div=slow)
    A(tx.setup())
    B(rx.setup())
    fr = E.frame([0xFF] * 6, [0x02, 0, 0x5E, 0x10, 0, 1], 0x0800, list(range(46)))
    _, got = run_both(tx.send(fr), rig.a.xfer, rx.receive(polls=20000), rig.b.xfer)
    check(got == (fr, True), "64-byte frame at %.1f ms per bit: %r" % (20e3 * slow / SM_HZ[sw], got))


# ---------------------------------------------------------------------------
# SRAM instruction memory, EXEC handshake, event bus, ALU (the improvements)
# ---------------------------------------------------------------------------


def test_imem_bank7_and_live_write(rig):
    """Word 8 of bank 7 (the upper half of the SRAM), reached by a far jump;
    then a WRITE_IMEM while it runs, picked up by the running program."""
    rig.fresh()
    a = rig.a
    a.xfer(P.cmd_smcfg(bank=7))
    a.write_imem(8, [P.set_(P.PINS, 0x17), P.jmp(9)])
    a.xfer(P.cmd_smcfg(bank=0))
    a.write_imem(0, [P.set_(P.X, P.far_code(7, 8)), P.mov(P.PC, P.X, P.MOV_BITREV)])
    a.ctrl(P.CTRL_SM_RST | P.CTRL_RUN)
    check(rig.probe()["a_uo"] == 0x17, "bank 7 ran: 0x%02x" % rig.probe()["a_uo"])
    # home bank 7 (it runs there already, so SMCFG doesn't move it), then
    # rewrite the word it sits on (JMP 9) while it runs
    a.xfer(P.cmd_smcfg(bank=7))
    a.write_imem(9, [P.set_(P.PINS, 0x0B), P.jmp(10)])
    check(rig.probe()["a_uo"] == 0x0B, "rewritten word ran: 0x%02x" % rig.probe()["a_uo"])


def test_exec_handshake(rig):
    """Per-state-machine EXEC registers: a pending WAIT refuses the next EXEC."""
    rig.fresh()
    a = rig.a
    r = a.xfer(P.cmd_exec(P.wait_event(1, 2), check=True))
    check(r[3] == 0x01, "WAIT pending on SM0: %r" % r)
    r = a.xfer(P.cmd_exec(P.set_(P.PINS, 0), check=True))
    check(r[3] == 0x11, "second EXEC refused: %r" % r)
    check(rig.probe()["a_uo"] == 0xFF, "refused SET didn't run")
    a.xfer(P.cmd_event(set_=0x04))
    check(a.xfer(P.cmd_exec_status())[1] == 0x10, "released, refusal reported")
    check(a.xfer(P.cmd_exec_status())[1] == 0x00, "refusal cleared")


def test_event_and_barrier(rig):
    """All four state machines (both blocks) start together on a global event,
    then meet at the barrier: pins 0-3 (one per state machine) fall together."""
    rig.fresh()
    a = rig.a
    for k, sm in enumerate((P.SM0, P.SM1, P.SM2, P.SM3)):
        a.select(sm)
        a.xfer(P.cmd_smcfg(base=k, bank=k & 1))
        a.write_imem(0, [P.wait_event(1, 7, keep=True), P.set_(P.X, 3 * k),
                         P.jmp(2, P.X_DEC, delay=7), P.wait_sync(), P.set_(P.PINS, 0), P.jmp(5)])
    a.xfer(P.cmd_owner(*P.owner_masks({0: 0, 1: 1, 2: 2, 3: 3})))
    a.xfer(P.cmd_sync(0xF))
    a.select(P.SM_ALL)
    a.ctrl(P.CTRL_SM_RST | P.CTRL_RUN)
    a.select(P.SM0)
    check(rig.probe()["a_uo"] & 0x0F == 0x0F, "all waiting")
    a.xfer(P.cmd_event(set_=0x80))
    check(rig.probe()["a_uo"] & 0x0F == 0x00, "all released: 0x%02x" % rig.probe()["a_uo"])
    check(a.xfer(P.cmd_sync(0xF))[1] == 0x00, "barrier state consumed")
    check(a.xfer(P.cmd_event_read())[1] == 0x80, "keep left the flag set")


def test_uart_into_channel(rig):
    """Chip A's UART TX -> chip B's UART RX on SM0, which pushes into byte
    channel 1 instead of its RX FIFO; SM3 (the other block) pulls the channel
    and pushes to its RX FIFO for the host. No host in between on chip B."""
    rig.fresh(LINK_UART)
    a, b = rig.a, rig.b
    b.select(P.SM3)
    b.xfer(P.cmd_smcfg(bank=1))
    b.write_imem(0, [P.pull(), P.mov(P.ISR, P.OSR), P.push(), P.jmp(0)])
    b.xfer(P.cmd_route(pull_ch=1))
    b.ctrl(P.CTRL_SM_RST | P.CTRL_RUN)
    b.select(P.SM0)
    b.xfer(P.cmd_route(push_ch=1))
    b.load(P.UART_RX)
    a.load(P.UART_TX)
    data = [0x31, 0xC4, 0x00, 0xFF, 0x5A]
    a.stream(data)
    b.select(P.SM3)
    got = b.stream(n_rx=len(data))
    check(got == data, "SM3 received %r" % got)


def test_alu_skip(rig):
    """ADD / SUB / XOR / OR / AND / CMP / INC / DEC and SKIP on the chip."""
    rig.fresh()
    a = rig.a
    a.load([
        P.set_(P.X, 5), P.set_(P.Y, 3), P.add(), P.mov(P.ISR, P.X), P.push(),   # 8
        P.sub(), P.mov(P.ISR, P.X), P.push(),                                     # 5
        P.xor(), P.or_(), P.and_(), P.mov(P.ISR, P.X), P.push(),                   # 3
        P.cmp(), P.skip(P.SKIP_EQ), P.set_(P.X, 0), P.inc(P.X), P.dec(P.Y),
        P.cmp(P.Y, P.X), P.skip(P.SKIP_GE), P.set_(P.X, 9), P.mov(P.ISR, P.X), P.push(),  # 9
        P.jmp(23),
    ])
    got = a.stream(n_rx=4)
    check(got == [8, 5, 3, 9], "ALU results %r" % got)


# ---------------------------------------------------------------------------
# Data memory and extension instructions
# ---------------------------------------------------------------------------


def mem_write(chip, addr, data):
    chip.xfer(P.cmd_mem_addr(addr))
    chip.xfer(P.cmd_mem_write(data))


def mem_read(chip, addr, n):
    chip.xfer(P.cmd_mem_addr(addr))
    return chip.xfer(P.cmd_mem_read(n))[1:]


def test_dmem_host(rig):
    """MEM_WRITE / MEM_READ, odd addresses (byte lanes) and the wrap at 2048,
    on both chips (each has its own 2 KB)."""
    rig.fresh()
    for name, chip, seed in (("A", rig.a, 0x3B), ("B", rig.b, 0xC5)):
        data = [(seed * (i + 7)) & 0xFF for i in range(48)]
        mem_write(chip, 301, data)
        got = mem_read(chip, 301, 48)
        check(got == data, "chip %s readback %r" % (name, got))
        mem_write(chip, P.DMEM_SIZE - 3, [1, 2, 3, 4, 5])
        got = mem_read(chip, P.DMEM_SIZE - 3, 3) + mem_read(chip, 0, 2)
        check(got == [1, 2, 3, 4, 5], "chip %s wrap %r" % (name, got))
    check(mem_read(rig.a, 301, 1) != mem_read(rig.b, 301, 1), "the chips' memories are separate")


def test_uart_buffer_to_buffer(rig):
    """Chip A's UART TX plays a frame from its TX buffer, chip B's UART RX
    captures it into its RX buffer: no FIFO traffic, the host only sets up
    and reads the memory afterwards."""
    rig.fresh(LINK_UART)
    a, b = rig.a, rig.b
    frame = [0x55, 0x00, 0xFF, 0xA5, 0x3C, 0x81, 0x7E, 0x12, 0xEF, 0x01, 0x80, 0x99]
    b.xfer(P.cmd_rxbuf(0x200, 64))
    b.xfer(P.cmd_route(push_ch=P.MEM))
    b.load(P.UART_RX)
    mem_write(a, 0x500, frame)
    a.xfer(P.cmd_txbuf(0x500, len(frame)))
    a.xfer(P.cmd_route(pull_ch=P.MEM))
    a.load(P.UART_TX)
    for _ in range(100):
        if P.dma_status(b.xfer(P.cmd_dma_status()))["rx"] >= len(frame):
            break
        time.sleep(0.02)
    st_a, st_b = P.dma_status(a.xfer(P.cmd_dma_status())), P.dma_status(b.xfer(P.cmd_dma_status()))
    check(st_a["tx"] == len(frame), "A sent %d bytes" % st_a["tx"])
    check(st_b["rx"] == len(frame), "B captured %d bytes" % st_b["rx"])
    got = mem_read(b, 0x200, len(frame))
    check(got == frame, "B's buffer %r" % got)
    check(b.status() & P.ST_RX_EMPTY, "nothing went to B's RX FIFO")


def test_ext_instructions(rig):
    """STORE / LOAD, TIME16 past 255, a timeout ending a WAIT that never
    releases (SKIP NT), and WRAP, read back through the RX FIFO."""
    rig.fresh()
    a = rig.a
    mem_write(a, 0x123, [0x00, 0x6D])
    for c in P.cmd_timeout(300):
        a.xfer(c)
    a.load([
        P.set_osr(0xB4), P.out(P.ISR, 8), P.set_(P.X, 3), P.set_osr(0x01), P.out(P.Y, 8),  # {Y, X} = 0x103
        P.set_(P.X, 0x03),
        P.mem_store(P.ISR),                        # [0x103] = 0xB4
        P.set_osr(0x23), P.out(P.X, 8),            # {Y, X} = 0x123
        P.mem_load(P.ISR, inc=True), P.push(),     # 0x00, then {Y, X} = 0x124
        P.mem_load(P.ISR), P.push(),               # 0x6D
        P.time16(), P.tmo(), P.wait_event(1, 6),   # event flag 6 stays clear: the timeout ends it
        P.time16(), P.skip(P.SKIP_NT), P.in_(P.Y, 8), P.push(),   # Y: the high byte, > 0
        P.jmp(20),
    ])
    got = a.stream(n_rx=3)
    check(got[:2] == [0x00, 0x6D], "LOAD %r" % got)
    check(got[2] == 1, "timeout after 300 cycles: TIME16 high byte %d" % got[2])
    check(mem_read(a, 0x103, 1) == [0xB4], "STORE")
    check(P.dma_status(a.xfer(P.cmd_dma_status()))["timed_out"], "T set")
    # WRAP: words 1-3 loop with no JMP, pushing X = 0, 1, 2, ...; word 4 (pins
    # 7) is never reached. (Checked through the data: the probes sample the
    # pins asynchronously, so a loop toggling them every cycle can't be read.)
    a.xfer(P.cmd_wrap(1, 3))
    a.load([P.set_(P.PINS, 0), P.in_(P.X, 8), P.push(), P.inc(P.X), P.set_(P.PINS, 7), P.jmp(5)])
    got = a.stream(n_rx=20)
    check(got == list(range(20)), "WRAP loop pushed %r" % got)
    check(rig.probe()["a_uo"] & 7 == 0, "WRAP never ran past top")
    a.xfer(P.cmd_wrap())
    a.read_rx(P.FIFO_DEPTH)  # the PUSH it waits on goes through; then word 4
    time.sleep(0.01)
    check(rig.probe()["a_uo"] & 7 == 7, "WRAP off runs past top")


TESTS = [test_reset_state, test_status, test_uart_loopback, test_spi_loopback,
         test_i2c_loopback, test_jmp_pin_upper_imem, test_two_sm_uarts, test_two_sm_irq,
         test_usb_enumeration, test_can_two_chips, test_can_arbitration,
         test_usb_and_can_together, test_i2c_long_and_exact_bytes, test_uart_formats,
         test_jtag_two_chips, test_swd_two_chips, test_ps2_two_chips, test_eth_two_chips,
         test_imem_bank7_and_live_write, test_exec_handshake, test_event_and_barrier,
         test_uart_into_channel, test_alu_skip, test_dmem_host, test_uart_buffer_to_buffer,
         test_ext_instructions]

if len(sys.argv) > 1:  # run only the named tests
    TESTS = [t for t in TESTS if any(name in t.__name__ for name in sys.argv[1:])]


def main():
    rig = Rig()
    print("SW[1:0] = %s" % format(rig.probe()["sw"], "02b"))
    failed = skipped = 0
    try:
        for test in TESTS:
            t0 = time.monotonic()
            try:
                note = test(rig)
                skipped += note is not None
                print("%-26s %s (%.1f s)" % (test.__name__, note or "PASS", time.monotonic() - t0))
            except Exception as e:
                failed += 1
                print("%-26s FAIL: %s" % (test.__name__, e))
    finally:
        rig.stp.run("src %d" % 0x0C)  # hand the host back to the header
        rig.stp.close()
    print("%d passed, %d failed, %d skipped" % (len(TESTS) - failed - skipped, failed, skipped))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
