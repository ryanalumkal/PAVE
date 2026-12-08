# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""JTAG (host/jtagpio.py): the controller against a software TAP, and chip A's
controller driving chip B's TAP emulator over tb_pair link 3 (the SPI wires:
TDI, TCK, TMS from A's uo[2:0], TDO back on A's ui[0])."""

import cocotb

import jtagpio as J
import pioemu as P
from bus_models import bit_of, set_bit
from proto_models import EX1DR, IR_BYPASS, IR_IDCODE, IR_USER, PDR, RTI, TLR, TapModel
from spi_host import spi_transfer
from test_protocols import LINK_SPI, no_errors, setup

IDCODE = 0x4BA00477


def runner(host):
    return lambda gen: P.arun(gen, lambda tx: spi_transfer(host, tx))


def a_jtag_pins(tb):
    uo = int(tb.a_uo_out.value)
    return (uo >> 1) & 1, (uo >> 2) & 1, uo & 1  # tck, tms, tdi


async def controller_vs_model(dut):
    a, _ = await setup(dut)
    tap = TapModel(dut.clk, lambda: a_jtag_pins(dut), lambda v: set_bit(dut.a_ui_ext, 0, v), IDCODE)
    cocotb.start_soon(tap.run())
    run = runner(a)
    ctl = J.Controller()
    await run(ctl.setup())
    await run(ctl.reset())
    return run, ctl, tap


@cocotb.test()
async def test_jtag_idcode_and_ir_capture(dut):
    """Reset, read IDCODE (the instruction after reset), and the IR capture
    value 0001 coming out while a new instruction goes in."""
    run, ctl, tap = await controller_vs_model(dut)
    assert tap.state == RTI
    assert await run(ctl.scan_dr(0, 32)) == IDCODE
    assert await run(ctl.scan_ir(IR_BYPASS, 4)) == 0b0001
    assert tap.ir == IR_BYPASS
    assert await run(ctl.scan_dr(0b1011, 4)) == 0b0110, "BYPASS: one cycle late, captured 0"
    half = P.BIT_CYCLES // 2
    assert set(tap.tck_high[1:]) == {half}, f"TCK high for {sorted(set(tap.tck_high[1:]))} cycles"  # [0]: high from reset
    assert min(tap.tck_low) == half, "TCK low for 5 cycles, longer only while the host catches up"
    no_errors(tap)


@cocotb.test()
async def test_jtag_user_register(dut):
    """Write a 16-bit data register and read it back (the old value comes out
    as the new one goes in), across reset."""
    run, ctl, tap = await controller_vs_model(dut)
    await run(ctl.scan_ir(IR_USER, 4))
    assert await run(ctl.scan_dr(0xBEEF, 16)) == 0
    assert await run(ctl.scan_dr(0x1234, 16)) == 0xBEEF
    assert tap.user == 0x1234
    await run(ctl.reset())
    assert tap.state == RTI and tap.ir == IR_IDCODE
    assert await run(ctl.scan_dr(0, 32)) == IDCODE
    no_errors(tap)


@cocotb.test()
async def test_jtag_pause_dr_and_long_scan(dut):
    """A raw TMS sequence through Pause-DR and back to Shift-DR, and a scan
    longer than the FIFOs (the host streams it; TCK stretches low)."""
    run, ctl, tap = await controller_vs_model(dut)
    await run(ctl.scan_ir(IR_USER, 4))
    # Shift 8 bits, Exit1, Pause (3 clocks), Exit2, Shift 8 more, Exit1, Update, RTI
    tms = [1, 0, 0] + [0] * 7 + [1] + [0, 0, 0] + [1, 0] + [0] * 7 + [1] + [1, 0]
    tdi = [0, 0, 0] + J.from_int(0xCD, 8) + [0, 0, 0] + [0, 0] + J.from_int(0xAB, 8) + [0, 0]
    await run(ctl.clocks(tms, tdi))
    assert PDR in tap.states and EX1DR in tap.states
    assert tap.user == 0xABCD
    pattern = [(i * 7 + 3) % 2 for i in range(200)]
    tdo = await run(ctl.scan(False, [0] * 16 + pattern))      # 216 bits through the 16-bit register
    assert tdo[:16] == J.from_int(0xABCD, 16)
    assert tdo[16:32] == [0] * 16 and tdo[32:] == pattern[:-16]
    no_errors(tap)


@cocotb.test()
async def test_jtag_two_chips(dut):
    """Chip A's controller (TCK = clk/20) and chip B's TAP emulator: IDCODE
    from B's queued DR bytes, IR capture 0001, the bits B received in each
    scan, and a scan through Pause-DR."""
    a, b = await setup(dut, LINK_SPI)
    ra, rb = runner(a), runner(b)
    tgt = J.Target()
    await rb(tgt.setup())
    await rb(tgt.queue_dr([0x77, 0x04, 0xA0, 0x4B]))           # IDCODE, LSB first
    ctl = J.Controller(div=2)
    await ra(ctl.setup())
    await ra(ctl.reset())
    assert await ra(ctl.scan_dr(0, 32)) == IDCODE
    assert await ra(ctl.scan_ir(0b1110, 4)) == 0b0001
    await rb(tgt.queue_dr([0x3C, 0x5A]))
    assert await ra(ctl.scan_dr(0x9A55, 16)) == 0x5A3C
    assert await ra(ctl.scan_dr(0b10110, 5)) == 1                # nothing queued: OSR still holds 0x01
    got = await rb(tgt.scans([32, 4, 16, 5]))
    assert got[0] == [0] * 32
    assert got[1] == J.from_int(0b1110, 4)
    assert got[2] == J.from_int(0x9A55, 16)
    assert got[3] == J.from_int(0b10110, 5)

    # Shift 4, Pause-DR for 2 clocks, Shift 4 more, Update
    await rb(tgt.queue_dr([0xE1]))
    tms = [1, 0, 0] + [0, 0, 0, 1] + [0, 0, 1, 0] + [0, 0, 0, 1] + [1, 0]
    tdi = [0, 0, 0] + [1, 0, 1, 1] + [0, 0, 0, 0] + [0, 1, 1, 0] + [0, 0]
    tdo = await ra(ctl.clocks(tms, tdi))
    assert tdo[3:7] + tdo[11:15] == J.from_int(0xE1, 8)
    assert (await rb(tgt.scans([8])))[0] == [1, 0, 1, 1, 0, 1, 1, 0]
