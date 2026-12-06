# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""The AUX units through the SPI host interface and pins only (so these run at
gate level too): the timer (IN TIMER), the random source (IN RAND, seed,
mask), delay jitter, and the matcher (rules, chaining, frames, IRQ, halt,
readback, dropped bytes)."""

import cocotb
from cocotb.triggers import ClockCycles, FallingEdge

import pioemu as P
from pio_model import lfsr_draw
from spi_host import spi_read_rx, spi_status, spi_transfer, spi_write_imem, spi_write_tx
from test_spi import reset


async def cmd(dut, data):
    return await spi_transfer(dut, data)


async def run(dut, program):
    """Load and start a program (halt, reset, run: the random source holds
    still while halted, so it starts stepping with the program)."""
    await cmd(dut, P.cmd_ctrl(0))
    await spi_write_imem(dut, 0, P.padded(program))
    await cmd(dut, P.cmd_ctrl(P.CTRL_SM_RST | P.CTRL_FIFO_CLR | P.CTRL_RUN))


async def read_all(dut):
    """Every byte in the RX FIFO (halt a program that keeps pushing first, or
    it refills the FIFO as fast as this drains it)."""
    out = []
    while not (await spi_status(dut)) & P.ST_RX_EMPTY:
        out += await spi_read_rx(dut, 1)
    return out


async def match_state(dut):
    """(rules tripped since cmd_matcher(), rules hit this frame)."""
    v = (await cmd(dut, P.cmd_match_read()))[1]
    return v >> 4, v & 15


async def irq_flags(dut):
    return (await cmd(dut, P.cmd_irq_flags(P.SM0)))[1] & 15


# ---------------------------------------------------------------------------
# Timer
# ---------------------------------------------------------------------------

PULSE_WIDTH = [
    P.wait(1, 0),
    P.in_(P.TIMER, 8),  # restart at the rising edge
    P.wait(0, 0),
    P.in_(P.TIMER, 8),  # cycles since: the pulse width
    P.push(),
    P.jmp(0),
]


async def pulse(dut, width):
    await FallingEdge(dut.clk)
    dut.ui_in.value = 1
    await ClockCycles(dut.clk, width, rising=False)
    dut.ui_in.value = 0


@cocotb.test()
async def test_timer_pulse_width(dut):
    """IN TIMER at both edges of a pulse reads its width in clock cycles,
    divided by 2^prescaler, and sticks at 255."""
    await reset(dut)
    # (from 2 cycles: a 1-cycle pulse is over before WAIT 0 starts waiting, and reads 2)
    for prescale, width, expect in [(0, 37, 37), (0, 2, 2), (2, 37, 9), (3, 200, 25),
                                    (0, 400, 255), (7, 1000, 7)]:
        await cmd(dut, P.cmd_timer(prescale))
        await run(dut, PULSE_WIDTH)
        await ClockCycles(dut.clk, 10)
        await pulse(dut, width)
        await ClockCycles(dut.clk, 20)
        got = await read_all(dut)
        assert got == [expect], f"prescale {prescale}, {width}-cycle pulse: read {got}, expected {expect}"


# ---------------------------------------------------------------------------
# Random source
# ---------------------------------------------------------------------------

def rand_loop(delay=0):
    return [P.in_(P.RAND, 8, delay=delay), P.push(), P.jmp(0)]


def predicted(seed, mask, n):
    """The k-th draw after seeding is the LFSR moved on 8 steps k times."""
    v, out = seed, []
    for _ in range(n):
        out.append(v & mask)
        v = lfsr_draw(v)
    return out


async def rand_bytes(dut, seed, mask=0xFF, delay=0):
    await cmd(dut, P.cmd_ctrl(0))
    await cmd(dut, P.cmd_seed(seed))
    await cmd(dut, P.cmd_rand_mask(mask))
    await run(dut, rand_loop(delay))
    await ClockCycles(dut.clk, 250)  # 16 bytes fill the RX FIFO; then PUSH stalls
    await cmd(dut, P.cmd_ctrl(0))
    return await read_all(dut)


@cocotb.test()
async def test_rand_reproducible(dut):
    """The bytes are the LFSR's draws from the seed, whatever the program's
    timing (a slower loop draws the same ones); the mask clears bits; another
    seed gives others; seed 0 acts as 1."""
    await reset(dut)
    first = await rand_bytes(dut, 0x1234)
    assert first == predicted(0x1234, 0xFF, P.FIFO_DEPTH), first
    assert await rand_bytes(dut, 0x1234, delay=7) == first, "timing changed the draws"
    assert await rand_bytes(dut, 0x4321) != first
    assert await rand_bytes(dut, 0x1234, mask=0x0F) == [b & 0x0F for b in first]
    assert await rand_bytes(dut, 0) == predicted(1, 0xFF, P.FIFO_DEPTH)


# ---------------------------------------------------------------------------
# Jitter
# ---------------------------------------------------------------------------

PERIOD_LOOP = [P.in_(P.TIMER, 8), P.push(), P.jmp(0)]  # 3 cycles per IN TIMER


async def periods(dut, jitter, seed=0xBEEF):
    await cmd(dut, P.cmd_ctrl(0))
    await cmd(dut, P.cmd_seed(seed))
    await cmd(dut, P.cmd_jitter(jitter))
    await cmd(dut, P.cmd_timer(0))
    await run(dut, PERIOD_LOOP)
    await ClockCycles(dut.clk, 600)
    await cmd(dut, P.cmd_ctrl(0))
    return (await read_all(dut))[1:]  # the first read counts from the reset


@cocotb.test()
async def test_jitter(dut):
    """Without jitter the loop takes exactly 3 cycles; with it, 3 to 3 + 3 * 7,
    varying, and the same from the same seed."""
    await reset(dut)
    assert set(await periods(dut, 0)) == {3}
    a = await periods(dut, 7)
    assert all(3 <= p <= 3 + 3 * 7 for p in a), a
    assert len(set(a)) > 3, f"jitter barely varies: {a}"
    assert await periods(dut, 7) == a, "same seed, different jitter"
    assert max(await periods(dut, 1)) <= 3 + 3, "mask 1 adds at most 1 cycle per instruction"
    await cmd(dut, P.cmd_jitter(0))


# ---------------------------------------------------------------------------
# Matcher
# ---------------------------------------------------------------------------

ECHO = [P.pull(), P.mov(P.ISR, P.OSR), P.push(), P.jmp(0)]                 # blocking PUSH
ECHO_DROP = [P.pull(), P.mov(P.ISR, P.OSR), P.push(blk=0), P.jmp(0)]       # drops when full


async def send(dut, data):
    await spi_write_tx(dut, data)
    await ClockCycles(dut.clk, 40)


@cocotb.test()
async def test_matcher_chain_irq_halt(dut):
    """An I2C-style rule pair: 0xA0 at position 0, then (chained) 0x10 later in
    the frame. The trip sets IRQ flag 2 and halts the state machine, leaving
    the bytes up to the match in the RX FIFO."""
    await reset(dut)
    await cmd(dut, P.cmd_rule(0, 0xA0, pos=0))
    await cmd(dut, P.cmd_rule(1, 0x10, chain=True, trip=True))
    await cmd(dut, P.cmd_rule(2, 0x11))                         # any position, no trip
    await cmd(dut, P.cmd_rule(3, 0x80, mask=0x80, enable=False))
    await cmd(dut, P.cmd_matcher(irq=2, halt=True))
    await run(dut, ECHO)

    # 0x10 before 0xA0, and 0xA0 not at position 0: nothing chains, no trip
    await send(dut, [0x10, 0xA0, 0x11])
    assert await match_state(dut) == (0, 0b0100)
    assert await irq_flags(dut) == 0
    assert (await spi_status(dut)) & P.ST_RUNNING

    # A new frame clears the hit flags (EXEC MOV FRAME, as a program would)
    await cmd(dut, P.cmd_exec(P.mov(P.FRAME, P.NULL)))
    await ClockCycles(dut.clk, 5)
    assert await match_state(dut) == (0, 0)

    await send(dut, [0xA0, 0x10, 0x55])
    assert await match_state(dut) == (0b0010, 0b0011)
    assert await irq_flags(dut) == 0b0100
    assert not (await spi_status(dut)) & P.ST_RUNNING, "the trip should halt the state machine"
    assert await read_all(dut) == [0x10, 0xA0, 0x11, 0xA0, 0x10], "bytes after the match were pushed"

    # cmd_matcher clears the tripped flags; the hit flags stay until the next frame
    await cmd(dut, P.cmd_matcher(irq=2, halt=True))
    assert await match_state(dut) == (0, 0b0011)


@cocotb.test()
async def test_matcher_sees_dropped_bytes(dut):
    """A byte a non-blocking PUSH drops (RX FIFO full) still goes past the
    matcher: a rule with no halt trips on it, and only sets the IRQ flag."""
    await reset(dut)
    await cmd(dut, P.cmd_rule(0, 0xEE, trip=True))
    for r in (1, 2, 3):
        await cmd(dut, P.cmd_rule(r, 0, enable=False))
    await cmd(dut, P.cmd_matcher(irq=1))
    await run(dut, ECHO_DROP)
    await send(dut, list(range(1, 17)))           # fills the RX FIFO
    assert await irq_flags(dut) == 0
    await send(dut, [0xEE])                        # dropped, but matched
    assert await irq_flags(dut) == 0b0010
    assert await match_state(dut) == (0b0001, 0b0001)
    assert (await spi_status(dut)) & P.ST_RUNNING, "no halt was asked for"
    assert await read_all(dut) == list(range(1, 17))


@cocotb.test()
async def test_matcher_positions_saturate(dut):
    """Positions count 0-14 and then stay at 15, so a rule at position 3 hits
    the 4th byte only, and a rule at 15 means any byte."""
    await reset(dut)
    await cmd(dut, P.cmd_rule(0, 0x42, pos=3, trip=True))
    for r in (1, 2, 3):
        await cmd(dut, P.cmd_rule(r, 0, enable=False))
    await cmd(dut, P.cmd_matcher(irq=3))
    await run(dut, ECHO)
    await send(dut, [0x42, 0x42, 0x42])
    assert await irq_flags(dut) == 0
    await send(dut, [0x42])
    assert await irq_flags(dut) == 0b1000
    assert await match_state(dut) == (1, 1)
