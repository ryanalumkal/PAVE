# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""Ethernet framing over Manchester code (host/ethpio.py): the transmitter at
10 Mbit/s timing and slower against a software receiver, the receiver
against a software sender with a clock 1% off, a bad FCS, and chip A's
transmitter to chip B's receiver (tb_pair link 2)."""

import cocotb

import ethpio as E
import pioemu as P
from bus_models import bit_of, set_bit
from proto_models import ManchesterMonitor, cycles, manchester_send
from spi_host import spi_transfer
from test_protocols import LINK_UART, no_errors, setup

DST, SRC = [0xFF] * 6, [0x02, 0x00, 0x5E, 0x10, 0x00, 0x01]


def runner(host):
    return lambda gen: P.arun(gen, lambda tx: spi_transfer(host, tx))


def short_frame(payload):
    """A frame body (no addresses) and its FCS: for checks that must fit the FIFO."""
    fcs = E.crc32(payload)
    return list(payload) + [(fcs >> (8 * i)) & 0xFF for i in range(4)]


async def wait_frames(clk, mon, n, limit=200_000):
    for _ in range(limit // 100):
        if len(mon.frames) >= n:
            return
        await cycles(clk, 100)


@cocotb.test()
async def test_eth_tx_10mbps(dut):
    """At 2 + 3 cycles per half bit (10 Mbit/s at 50 MHz) every transition is
    on the grid, preamble and SFD are right, the FCS checks and the frame ends
    high. The frame fits the TX FIFO: the host can't refill it at this rate."""
    a, _ = await setup(dut)
    mon = ManchesterMonitor(dut.clk, lambda: bit_of(dut.a_uo_out, 0), 2, 3)
    cocotb.start_soon(mon.run())
    run = runner(a)
    tx = E.Tx(h1=2, h2=3)
    await run(tx.setup())
    body = short_frame([0xDE, 0xAD, 0xBE])
    await run(tx.send(body))
    await wait_frames(dut.clk, mon, 1)
    assert mon.frames == [(body, True, True)]
    no_errors(mon)


@cocotb.test()
async def test_eth_tx_full_frame(dut):
    """A minimum-size frame (64 bytes, padded) at 80 cycles per bit, which
    the host can stream into the TX FIFO as it goes."""
    a, _ = await setup(dut)
    mon = ManchesterMonitor(dut.clk, lambda: bit_of(dut.a_uo_out, 0), 40, 40)
    cocotb.start_soon(mon.run())
    run = runner(a)
    tx = E.Tx(h1=5, h2=5, div=8)
    await run(tx.setup())
    fr = E.frame(DST, SRC, 0x0800, list(range(1, 29)))
    assert len(fr) == 64
    await run(tx.send(fr))
    await wait_frames(dut.clk, mon, 1, 400_000)
    assert mon.frames == [(fr, True, True)]
    no_errors(mon)


async def rx_setup(dut, div):
    a, _ = await setup(dut)
    run = runner(a)
    rx = E.Rx(div=div)
    await run(rx.setup())
    return run, rx, lambda v: set_bit(dut.a_ui_ext, 0, v)


@cocotb.test()
async def test_eth_rx_rate_error(dut):
    """The receiver (20 cycles per bit) follows senders 1% fast and 1% slow,
    finds the SFD after the preamble and checks the FCS."""
    run, rx, line = await rx_setup(dut, 1)
    for err in (+0.01, -0.01):
        body = short_frame([0x11, 0x22, 0x33, 0x44, 0x55, 0x66])
        bit_ns = E.RX_CPB * 10 / (1 + err)
        cocotb.start_soon(manchester_send(line, E.PREAMBLE + [E.SFD] + body, bit_ns))
        assert await run(rx.receive()) == (body, True), f"rate error {err:+.0%}"


@cocotb.test()
async def test_eth_rx_bad_fcs_and_full_frame(dut):
    """A corrupted frame is reported (status 0); a full 64-byte frame at 80
    cycles per bit (the host drains the RX FIFO as it comes)."""
    run, rx, line = await rx_setup(dut, 4)
    body = short_frame([0xA5] * 6)
    body[2] ^= 0x10
    cocotb.start_soon(manchester_send(line, E.PREAMBLE + [E.SFD] + body, 800))
    assert await run(rx.receive()) == (body, False)
    fr = E.frame(DST, SRC, 0x88B5, [0x5A, 0xC3] * 10)
    cocotb.start_soon(manchester_send(line, E.PREAMBLE + [E.SFD] + fr, 800))
    assert await run(rx.receive(polls=5000)) == (fr, True)


@cocotb.test()
async def test_eth_two_chips(dut):
    """Chip A's transmitter to chip B's receiver, 80 cycles per bit: a
    minimum-size frame, then a short one."""
    a, b = await setup(dut, LINK_UART)
    ra, rb = runner(a), runner(b)
    tx, rx = E.Tx(h1=5, h2=5, div=8), E.Rx(div=4)
    await ra(tx.setup())
    await rb(rx.setup())
    await cycles(dut.clk, 100)
    for fr in (E.frame(DST, SRC, 0x0800, list(range(46))), short_frame([0x01, 0x80, 0xFF])):
        task = cocotb.start_soon(rb(rx.receive(polls=5000)))
        await ra(tx.send(fr))
        assert await task == (fr, True)
