# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""UART frame formats other than 8N1 (pioemu.uart_tx_program() /
uart_rx_program()): 5-9 data bits, parity N/E/O/M/S, 1, 1.5 or 2 stop bits.
Each format against a software peer that checks the bit timing, parity and
stop bits, and chip to chip (tb_pair link 2)."""

import cocotb

import pioemu as P
from bus_models import bit_of, set_bit
from host_ops import start, stream, wait_idle
from proto_models import BIT, UartFmtMonitor, uart_fmt_send
from test_protocols import LINK_UART, no_errors, setup

FORMATS = ["7N2", "9N1", "8E1", "7O1", "5N1.5", "9E2", "6M1", "8S2", "8N2", "9O1.5"]
CHARS = [0x000, 0x1FF, 0x155, 0x0AA, 0x123, 0x081, 0x07E]


def masked(chars, fmt):
    data = P.uart_format(fmt)[0]
    return [c & ((1 << data) - 1) for c in chars]


async def until_chars(clk, mon, n, limit=4000):
    """Wait until the monitor has n characters, then a frame more."""
    for _ in range(limit // BIT):
        if len(mon.chars) >= n:
            break
        await wait_idle(clk, BIT)
    await wait_idle(clk, 13 * BIT)


@cocotb.test()
@cocotb.parametrize(fmt=FORMATS)
async def test_uart_format_tx(dut, fmt):
    """The transmitter against a monitor: bit grid, parity, every stop bit."""
    a, _ = await setup(dut)
    mon = UartFmtMonitor(dut.clk, lambda: bit_of(dut.a_uo_out, 0), fmt)
    cocotb.start_soon(mon.run())
    await start(a, P.uart_tx_program(fmt))
    await wait_idle(dut.clk, 2 * BIT)
    await stream(a, P.uart_tx_bytes(CHARS, fmt))
    await until_chars(dut.clk, mon, len(CHARS))
    assert mon.chars == masked(CHARS, fmt)
    no_errors(mon)


@cocotb.test()
@cocotb.parametrize(fmt=FORMATS)
async def test_uart_format_rx(dut, fmt):
    """The receiver against a software sender, back to back, then with a bad
    parity bit and a framing error, which the host sees in the decode."""
    a, _ = await setup(dut)
    set_bit(dut.a_ui_ext, 0, 1)
    await start(a, P.uart_rx_program(fmt))
    await wait_idle(dut.clk, 2 * BIT)
    line = lambda v: set_bit(dut.a_ui_ext, 0, v)  # noqa: E731
    chars = masked(CHARS[:4], fmt)
    cocotb.start_soon(uart_fmt_send(dut.clk, line, chars, fmt))
    got = P.uart_rx_decode(await stream(a, n_rx=P.uart_rx_count(4, fmt)), fmt)
    assert got == [(c, True, True) for c in chars]

    bad = masked([0x5A, 0x33, 0x0F], fmt)
    cocotb.start_soon(uart_fmt_send(dut.clk, line, bad, fmt, gap=2, bad_parity={0}, bad_stop={1}))
    got = P.uart_rx_decode(await stream(a, n_rx=P.uart_rx_count(3, fmt)), fmt)
    parity = P.uart_format(fmt)[1]
    assert [v for v, _, _ in got] == bad
    assert got[0][1] == (parity == "N"), "a wrong parity bit is reported"
    assert got[1][2] is False, "a 0 stop bit is reported"
    assert got[2] == (bad[2], True, True)


@cocotb.test()
@cocotb.parametrize(fmt=FORMATS)
async def test_uart_format_loopback(dut, fmt):
    """Chip A's transmitter to chip B's receiver."""
    a, b = await setup(dut, LINK_UART)
    await start(a, P.uart_tx_program(fmt))
    await wait_idle(dut.clk, 2 * BIT)
    await start(b, P.uart_rx_program(fmt))
    chars = masked(CHARS, fmt)
    await stream(a, P.uart_tx_bytes(chars, fmt))
    got = P.uart_rx_decode(await stream(b, n_rx=P.uart_rx_count(len(chars), fmt)), fmt)
    assert got == [(c, True, True) for c in chars]


@cocotb.test()
async def test_uart_8n1_generated_matches_fixed(dut):
    """uart_tx_program("8N1") keeps UART_TX's timing (and a monitor agrees)."""
    a, _ = await setup(dut)
    mon = UartFmtMonitor(dut.clk, lambda: bit_of(dut.a_uo_out, 0), "8N1")
    cocotb.start_soon(mon.run())
    await start(a, P.uart_tx_program("8N1"))
    data = [0x55, 0x00, 0xFF, 0xA5]
    await stream(a, P.uart_tx_bytes(data, "8N1"))
    await until_chars(dut.clk, mon, len(data))
    assert mon.chars == data
    no_errors(mon)
