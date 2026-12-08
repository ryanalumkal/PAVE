# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""PS/2 (host/ps2pio.py): the device program against a software host, the
host program against a software device, and chip A's device with chip B's
host on tb_pair link 1. DATA is the shared open-drain line (uio[7]); CLK
is uo[1] / ui[1] (pad=False), made into an open-drain line here by ANDing
the chip's uo[1] with the software peer and feeding it back on ui[1]."""

import cocotb
from cocotb.triggers import FallingEdge

import pioemu as P
import ps2pio as K
from bus_models import bit_of, set_bit
from proto_models import BIT, Ps2DeviceModel, Ps2HostModel, cycles
from spi_host import spi_transfer
from test_protocols import LINK_I2C, no_errors, setup


def runner(host):
    return lambda gen: P.arun(gen, lambda tx: spi_transfer(host, tx))


class ClkWire:
    """CLK = chip A's uo[1] AND the software peer (released = 1), fed to ui[1]."""

    def __init__(self, dut):
        self.dut, self.peer = dut, 1

    def level(self):
        return bit_of(self.dut.a_uo_out, 1) & self.peer

    async def run(self):
        while True:
            await FallingEdge(self.dut.clk)
            set_bit(self.dut.a_ui_ext, 1, self.level())


def sda(dut):
    return lambda: int(dut.sda.value)


def pull_sda(dut):
    return lambda low: setattr(dut.sda_pull, "value", int(bool(low)))


async def device_vs_host_model(dut):
    a, _ = await setup(dut)
    wire = ClkWire(dut)
    cocotb.start_soon(wire.run())
    host = Ps2HostModel(dut.clk, wire.level, sda(dut), lambda low: setattr(wire, "peer", int(not low)), pull_sda(dut))
    cocotb.start_soon(host.run())
    run = runner(a)
    dev = K.Ps2(device=True, div=1, pad=False)
    await run(dev.setup())
    return run, dev, host, wire


@cocotb.test()
async def test_ps2_device_sends(dut):
    """Scan codes from the device: 11-bit frames with odd parity, 10 cycles
    per clock (5 low), read by the host on falling edges."""
    run, dev, host, _ = await device_vs_host_model(dut)
    codes = [0x1C, 0xF0, 0x1C, 0x00, 0xFF, 0xE0, 0x75]
    await run(dev.send(codes))
    for _ in range(300):
        if len(host.frames) == len(codes):
            break
        await cycles(dut.clk, BIT)
    assert host.frames == codes
    no_errors(host)


@cocotb.test()
async def test_ps2_device_receives_and_answers(dut):
    """The host sends commands (reset, set LEDs): the device clocks each in
    and ACKs it, and its driver answers (0xFA, 0xAA)."""
    run, dev, host, _ = await device_vs_host_model(dut)
    assert await host.send(0xFF) is True
    assert await run(dev.receive(1)) == [(0xFF, True)]
    await run(dev.send([0xFA, 0xAA]))
    for _ in range(300):
        if len(host.frames) == 2:
            break
        await cycles(dut.clk, BIT)
    assert host.frames == [0xFA, 0xAA]
    assert await host.send(0xED) is True
    assert await host.send(0x02) is True
    assert await run(dev.receive(2)) == [(0xED, True), (0x02, True)]
    no_errors(host)


@cocotb.test()
async def test_ps2_device_inhibit(dut):
    """While the host holds CLK low, the device keeps its bytes; it sends
    them once CLK is released."""
    run, dev, host, wire = await device_vs_host_model(dut)
    host.sending = True                    # the model doesn't decode its own inhibit
    wire.peer = 0
    await run(dev.send([0x29]))
    await cycles(dut.clk, 40 * BIT)
    assert host.frames == []
    wire.peer = 1
    await cycles(dut.clk, 2)
    host.sending = False
    for _ in range(100):
        if host.frames:
            break
        await cycles(dut.clk, BIT)
    assert host.frames == [0x29]
    no_errors(host)


async def host_vs_device_model(dut):
    a, _ = await setup(dut)
    wire = ClkWire(dut)
    cocotb.start_soon(wire.run())
    dev = Ps2DeviceModel(dut.clk, wire.level, sda(dut), lambda low: setattr(wire, "peer", int(not low)), pull_sda(dut))
    cocotb.start_soon(dev.run())
    run = runner(a)
    host = K.Ps2(device=False, div=1, pad=False)
    await run(host.setup())
    return run, host, dev


@cocotb.test()
async def test_ps2_host_receives(dut):
    """The host program reads a device's frames, checking parity and stop."""
    run, host, dev = await host_vs_device_model(dut)
    for code in (0x1C, 0xF0, 0x1C):
        await dev.send(code)
    assert await run(host.receive(3)) == [(0x1C, True), (0xF0, True), (0x1C, True)]
    bad = [0] + [(0x5A >> i) & 1 for i in range(8)] + [0, 1]  # 0x5A has 4 ones: odd parity is 1
    await dev.send(0x5A, bits=bad)
    assert await run(host.receive(1)) == [(0x5A, False)]
    no_errors(dev)


@cocotb.test()
async def test_ps2_host_sends(dut):
    """The host program inhibits, requests to send, clocks out a command on
    the device's clock and reads the device's ACK."""
    run, host, dev = await host_vs_device_model(dut)
    assert await run(host.send([0xF4, 0xF3, 0x0A])) == [True, True, True]
    assert dev.received == [0xF4, 0xF3, 0x0A]
    await dev.send(0xFA)
    assert await run(host.receive(1)) == [(0xFA, True)]
    no_errors(dev)


@cocotb.test()
async def test_ps2_two_chips(dut):
    """Chip A's device and chip B's host on the I2C link: DATA shared, CLK
    from A's uo[1] to B's ui[1] (B's inhibit isn't wired: A starts on DATA low)."""
    a, b = await setup(dut, LINK_I2C)
    set_bit(dut.a_ui_ext, 1, 1)            # A reads CLK released
    ra, rb = runner(a), runner(b)
    dev, host = K.Ps2(device=True, div=1, pad=False), K.Ps2(device=False, div=1, pad=False)
    await ra(dev.setup())
    await rb(host.setup())
    await ra(dev.send([0xAA, 0x1C, 0xF0]))
    assert await rb(host.receive(3)) == [(0xAA, True), (0x1C, True), (0xF0, True)]
    assert await rb(host.send([0xFF, 0xED])) == [True, True]
    assert await ra(dev.receive(2)) == [(0xFF, True), (0xED, True)]
