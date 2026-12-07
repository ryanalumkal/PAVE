# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""The shared data memory and the extension instructions, through the SPI host
interface and pins only (so these run at gate level too): host MEM read /
write, RX / TX buffers (stop and ring, marks, DMASTAT), LOAD / STORE, PEEK,
the timeout (TMO, SKIP T) on WAIT / PULL, WAIT EDGE, WAIT ANY, TIME16, MATCH,
WRAP, and all four state machines sharing the memory with the host."""

import random

import cocotb
from cocotb.triggers import ClockCycles, FallingEdge

import pioemu as P
from spi_host import spi_read_rx, spi_status, spi_transfer, spi_write_imem
from test_spi import reset

SMS = (P.SM0, P.SM1, P.SM2, P.SM3)


async def cmd(dut, data):
    return await spi_transfer(dut, data)


async def run(dut, program, sm=P.SM0, bank=0):
    """Halt sm, load program into its home bank, reset it and start it."""
    await cmd(dut, P.cmd_select(sm))
    await cmd(dut, P.cmd_ctrl(0))
    await cmd(dut, P.cmd_smcfg(bank=bank))
    await spi_write_imem(dut, 0, P.padded(program))
    await cmd(dut, P.cmd_ctrl(P.CTRL_SM_RST | P.CTRL_FIFO_CLR | P.CTRL_RUN))


async def mem_write(dut, addr, data):
    await cmd(dut, P.cmd_mem_addr(addr))
    await cmd(dut, P.cmd_mem_write(data))


async def mem_read(dut, addr, n):
    await cmd(dut, P.cmd_mem_addr(addr))
    return list((await cmd(dut, P.cmd_mem_read(n)))[1:])


async def dma(dut):
    return P.dma_status(await cmd(dut, P.cmd_dma_status()))


async def read_all(dut):
    out = []
    while not (await spi_status(dut)) & P.ST_RX_EMPTY:
        out += await spi_read_rx(dut, 1)
        assert len(out) <= 2 * P.FIFO_DEPTH, f"the program keeps pushing: {out}"
    return out


def uo(dut):
    return int(dut.uo_out.value)


def byte_x(v):
    """Instructions that leave X = v (0-255): SET OSR, then OUT X."""
    return [P.set_osr(v), P.out(P.X, 8)]


def byte_isr(v):
    return [P.set_osr(v), P.out(P.ISR, 8)]


# ---------------------------------------------------------------------------
# Host access
# ---------------------------------------------------------------------------


@cocotb.test()
async def test_mem_host_read_write(dut):
    """MEM_WRITE / MEM_READ at a counting address, which wraps from 2047 to 0;
    bytes are independent (byte lanes of the 16-bit macro)."""
    await reset(dut)
    rng = random.Random(1)
    data = [rng.getrandbits(8) for _ in range(40)]
    await mem_write(dut, 100, data)
    assert await mem_read(dut, 100, 40) == data
    # odd start, a single byte between two others
    await mem_write(dut, 101, [0x5A])
    assert await mem_read(dut, 100, 3) == [data[0], 0x5A, data[2]]
    # across the end of memory
    tail = [rng.getrandbits(8) for _ in range(12)]
    await mem_write(dut, P.DMEM_SIZE - 6, tail)
    assert await mem_read(dut, P.DMEM_SIZE - 6, 6) == tail[:6]
    assert await mem_read(dut, 0, 6) == tail[6:]
    # a read straight after a write to the same address in one transaction pair
    await mem_write(dut, 500, [1, 2, 3])
    await mem_write(dut, 501, [0x77])
    assert await mem_read(dut, 500, 3) == [1, 0x77, 3]


# ---------------------------------------------------------------------------
# LOAD / STORE
# ---------------------------------------------------------------------------

LOAD_STORE = (
    byte_isr(0xA7) + [
        P.set_(P.X, 5), P.set_(P.Y, 1),
        P.mem_store(P.ISR, inc=True),     # [0x105] = 0xA7; {Y, X} = 0x106
        P.mem_load(P.OSR, inc=True),      # OSR = [0x106] (the host's); {Y, X} = 0x107
        P.mov(P.ISR, P.OSR), P.push(),
        P.in_(P.X, 8), P.push(),
        P.set_(P.X, 5), P.mem_load(P.OSR),  # the byte just stored (the write buffer drained)
        P.mov(P.ISR, P.OSR), P.push(),
    ] + byte_isr(0x3E) + [
        P.mem_store(P.ISR), P.mem_load(P.ISR),  # store and load the same byte back to back
        P.push(),
    ]
)


@cocotb.test()
async def test_load_store(dut):
    """STORE writes ISR at {Y[2:0], X}, LOAD reads into OSR / ISR, both post-
    increment {Y, X}; a LOAD straight after a STORE sees the new byte. Also at
    a clock divider, where the byte comes back while the state machine waits
    (the ld_valid path)."""
    await reset(dut)
    for div in (1, 4):
        await mem_write(dut, 0x105, [0x00, 0xC3])
        await cmd(dut, P.cmd_select(P.SM0))
        await cmd(dut, P.cmd_clkdiv(div))
        await run(dut, LOAD_STORE + [P.jmp(len(LOAD_STORE))])
        await ClockCycles(dut.clk, 60 * div)
        got = await read_all(dut)
        assert got == [0xC3, 0x07, 0xA7, 0x3E], f"clkdiv {div}: {[hex(v) for v in got]}"
        assert await mem_read(dut, 0x105, 2) == [0x3E, 0xC3]
    await cmd(dut, P.cmd_clkdiv(1))


# ---------------------------------------------------------------------------
# RX buffer
# ---------------------------------------------------------------------------

COUNT_PUSH = [P.in_(P.X, 8), P.push(), P.inc(P.X), P.jmp(0)]


@cocotb.test()
async def test_rx_buffer(dut):
    """PUSH to the RX buffer (ROUTE[3]): stop mode fills len bytes and stalls;
    ring mode keeps the last len and sets rx_wrapped; RX commit / discard move
    the count back to the mark."""
    await reset(dut)
    base = 0x300
    await mem_write(dut, base, [0xEE] * 8)
    await cmd(dut, P.cmd_select(P.SM0))
    await cmd(dut, P.cmd_route(push_ch=P.MEM))
    await cmd(dut, P.cmd_rxbuf(base, 5))
    await run(dut, COUNT_PUSH)
    await ClockCycles(dut.clk, 100)
    assert await mem_read(dut, base, 8) == [0, 1, 2, 3, 4, 0xEE, 0xEE, 0xEE]
    st = await dma(dut)
    assert st["rx"] == 5 and not st["rx_wrapped"], st
    assert (await spi_status(dut)) & P.ST_RX_EMPTY, "nothing went to the RX FIFO"
    # the host empties it: a new setup starts the count again (X carries on)
    await cmd(dut, P.cmd_rxbuf(base, 5))
    await ClockCycles(dut.clk, 40)
    assert await mem_read(dut, base, 6) == [5, 6, 7, 8, 9, 0xEE]

    # ring mode: the last 4 values, each at its count modulo 4
    await cmd(dut, P.cmd_ctrl(0))
    await cmd(dut, P.cmd_rxbuf(base, 4, ring=True))
    await cmd(dut, P.cmd_ctrl(P.CTRL_SM_RST | P.CTRL_RUN))
    await ClockCycles(dut.clk, 150)
    await cmd(dut, P.cmd_ctrl(0))
    ring = await mem_read(dut, base, 4)
    st = await dma(dut)
    assert st["rx_wrapped"], st
    newest = ring[(st["rx"] - 1) % 4]
    assert newest > 8, ring
    assert sorted(ring) == list(range(newest - 3, newest + 1)), ring
    assert all(v % 4 == i for i, v in enumerate(ring)), ring

    # transactions: 1, 2, commit, 3, discard, 4 -> 1, 2, 4
    await cmd(dut, P.cmd_rxbuf(base, 8))
    await run(dut, [
        P.set_(P.X, 1), P.in_(P.X, 8), P.push(),
        P.set_(P.X, 2), P.in_(P.X, 8), P.push(),
        P.set_(P.SET_FIFO, P.FIFO_RX_COMMIT),
        P.set_(P.X, 3), P.in_(P.X, 8), P.push(),
        P.set_(P.SET_FIFO, P.FIFO_RX_DISCARD),
        P.set_(P.X, 4), P.in_(P.X, 8), P.push(),
        P.jmp(14),
    ])
    await ClockCycles(dut.clk, 40)
    assert (await mem_read(dut, base, 3)) == [1, 2, 4]
    st = await dma(dut)
    assert (st["rx"], st["rx_mark"]) == (3, 2), st
    await cmd(dut, P.cmd_route())


# ---------------------------------------------------------------------------
# TX buffer and PEEK
# ---------------------------------------------------------------------------

ECHO = [P.pull(), P.in_(P.OSR, 8), P.push(), P.jmp(0)]


@cocotb.test()
async def test_tx_buffer(dut):
    """PULL from the TX buffer (ROUTE[7]): stop mode plays len bytes then
    stalls; ring mode repeats them; TX commit / rewind replay; PEEK reads
    the next byte without taking it."""
    await reset(dut)
    base = 0x400
    msg = [0x48, 0x65, 0x6C, 0x6C, 0x6F]
    await mem_write(dut, base, msg)
    await cmd(dut, P.cmd_select(P.SM0))
    await cmd(dut, P.cmd_route(pull_ch=P.MEM))
    await cmd(dut, P.cmd_txbuf(base, 5))
    await run(dut, ECHO)
    await ClockCycles(dut.clk, 60)
    assert await read_all(dut) == msg
    st = await dma(dut)
    assert st["tx"] == 5, st

    # ring: the first 3 bytes over and over, until the RX FIFO is full
    await cmd(dut, P.cmd_ctrl(0))
    await cmd(dut, P.cmd_txbuf(base, 3, ring=True))
    await cmd(dut, P.cmd_ctrl(P.CTRL_SM_RST | P.CTRL_FIFO_CLR | P.CTRL_RUN))
    await ClockCycles(dut.clk, 150)
    await cmd(dut, P.cmd_ctrl(0))
    got = await read_all(dut)
    assert got == (msg[:3] * 6)[:P.FIFO_DEPTH], got

    # commit after the first byte, rewind after the third: the second and third again
    await cmd(dut, P.cmd_txbuf(base, 5))
    await run(dut, [
        P.pull(), P.in_(P.OSR, 8), P.push(),
        P.set_(P.SET_FIFO, P.FIFO_TX_COMMIT),
        P.pull(), P.in_(P.OSR, 8), P.push(),
        P.pull(), P.in_(P.OSR, 8), P.push(),
        P.set_(P.SET_FIFO, P.FIFO_TX_REWIND),
        P.pull(), P.in_(P.OSR, 8), P.push(),
        P.jmp(14),
    ])
    await ClockCycles(dut.clk, 60)
    assert await read_all(dut) == [msg[0], msg[1], msg[2], msg[1]]
    st = await dma(dut)
    assert (st["tx"], st["tx_mark"]) == (2, 1), st  # rewound to 1, then one more PULL

    # PEEK: non-blocking on an empty buffer leaves X; then the next byte, twice
    await cmd(dut, P.cmd_txbuf(base, 2))
    await cmd(dut, P.cmd_ctrl(P.CTRL_SM_RST | P.CTRL_FIFO_CLR))  # restarts the buffers
    await run(dut, [
        P.set_(P.SET_FIFO, P.FIFO_TX_FLUSH),   # empty: count = len
        P.set_(P.X, 9), P.peek(P.X, block=False), P.in_(P.X, 8), P.push(),
        P.set_(P.SET_FIFO, P.FIFO_TX_REWIND),  # the mark moved to len too: still empty
        P.peek(P.Y, block=False), P.in_(P.Y, 8), P.push(),
        P.jmp(9),
    ])
    await ClockCycles(dut.clk, 40)
    assert await read_all(dut) == [9, 0]
    await cmd(dut, P.cmd_txbuf(base + 2, 2))
    await run(dut, [
        P.peek(P.X), P.in_(P.X, 8), P.push(),
        P.peek(P.ISR), P.push(),
        P.pull(), P.in_(P.OSR, 8), P.push(),
        P.pull(), P.in_(P.OSR, 8), P.push(),
        P.jmp(11),
    ])
    await ClockCycles(dut.clk, 60)
    assert await read_all(dut) == [msg[2], msg[2], msg[2], msg[3]]
    await cmd(dut, P.cmd_route())


# ---------------------------------------------------------------------------
# Timeout
# ---------------------------------------------------------------------------

def timed(stall):
    """Restart the timer, arm the timeout, stall, then {Y, X} = cycles since;
    pins = 1 if it timed out (SKIP NT skips that), and push X and Y."""
    return [P.set_(P.PINS, 0), P.time16(), P.tmo(), stall, P.time16(),
            P.skip(P.SKIP_NT), P.set_(P.PINS, 1),
            P.in_(P.X, 8), P.push(), P.in_(P.Y, 8), P.push(), P.jmp(11)]


@cocotb.test()
async def test_timeout(dut):
    """TMO arms the timeout; when it runs out a stalled WAIT, PULL or PEEK goes
    on without its effect and T is set (SKIP T / NT, DMASTAT); one that
    releases first leaves T clear. The prescaler divides the ticks."""
    await reset(dut)
    await cmd(dut, P.cmd_select(P.SM0))
    for ticks, pre in ((20, 0), (10, 3)):
        for cmd_ in P.cmd_timeout(ticks, pre):
            await cmd(dut, cmd_)
        for stall in (P.wait(1, 0), P.pull(), P.peek(P.OSR), P.wait_edge(True, 0)):
            await run(dut, timed(stall))
            await ClockCycles(dut.clk, ticks * (1 << pre) + 40)
            x, y = await read_all(dut)
            elapsed = x | y << 8
            want = ticks << pre
            assert uo(dut) & 1 == 1, f"{stall:#06x}: no timeout"
            assert want <= elapsed <= want + (1 << pre) + 3, f"{stall:#06x}: {elapsed} cycles, want {want}"
            assert (await dma(dut))["timed_out"]
    # released before the timeout: T clear, pins stay 0 (the timeout runs on
    # until TMO 0, so make it long enough to still be clear when read here)
    for cmd_ in P.cmd_timeout(5000):
        await cmd(dut, cmd_)
    await run(dut, timed(P.wait(1, 0)))
    await ClockCycles(dut.clk, 30)
    await FallingEdge(dut.clk)
    dut.ui_in.value = 1
    await ClockCycles(dut.clk, 20)
    dut.ui_in.value = 0
    x, y = await read_all(dut)
    assert uo(dut) & 1 == 0 and not (await dma(dut))["timed_out"]
    assert 30 <= (x | y << 8) <= 60, x | y << 8  # from the start (end of the CTRL command)
    # TMO 0 stops it: the WAIT then stalls for good
    for cmd_ in P.cmd_timeout(5):
        await cmd(dut, cmd_)
    await run(dut, [P.set_(P.PINS, 0), P.tmo(), P.tmo(False), P.wait(1, 0), P.set_(P.PINS, 1),
                    P.jmp(5)])
    await ClockCycles(dut.clk, 60)
    assert uo(dut) & 1 == 0


# ---------------------------------------------------------------------------
# WAIT EDGE, WAIT ANY, TIME16, MATCH, WRAP
# ---------------------------------------------------------------------------


@cocotb.test()
async def test_wait_edge(dut):
    """WAIT EDGE waits for a change, not a level: a pin already high doesn't
    release WAIT EDGE rising."""
    await reset(dut)
    dut.ui_in.value = 2
    await run(dut, [P.set_(P.PINS, 0), P.wait_edge(True, 1), P.set_(P.PINS, 1),
                    P.wait_edge(False, 1), P.set_(P.PINS, 2), P.jmp(1)])
    await ClockCycles(dut.clk, 20)
    assert uo(dut) == 0, "released on a level"
    dut.ui_in.value = 0
    await ClockCycles(dut.clk, 20)
    assert uo(dut) == 0, "released on a falling edge"
    dut.ui_in.value = 2
    await ClockCycles(dut.clk, 5)
    assert uo(dut) == 1
    dut.ui_in.value = 0
    await ClockCycles(dut.clk, 5)
    assert uo(dut) == 2
    dut.ui_in.value = 1  # another pin: no edge on pin 1
    await ClockCycles(dut.clk, 10)
    assert uo(dut) == 2


@cocotb.test()
async def test_wait_any(dut):
    """WAIT ANY on the pins (high or low) in the mask X, and on the global
    event flags (taking those that fired with clear)."""
    await reset(dut)
    prog = [P.set_(P.X, 0b0110), P.wait_any(P.ANY_PINS_HIGH), P.in_(P.X, 8), P.push(),
            P.set_(P.X, 0b0011), P.wait_any(P.ANY_PINS_LOW), P.in_(P.X, 8), P.push(),
            P.set_(P.X, 0b1100), P.wait_any(P.ANY_EVENTS, clear=True), P.in_(P.X, 8), P.push(),
            P.jmp(12)]
    dut.ui_in.value = 0b1001
    await run(dut, prog)
    await ClockCycles(dut.clk, 20)
    assert await read_all(dut) == []
    dut.ui_in.value = 0b1011  # pin 1 high; then waiting for pin 0 or 1 low
    await ClockCycles(dut.clk, 10)
    assert await read_all(dut) == [0b0010]
    dut.ui_in.value = 0b1010
    await ClockCycles(dut.clk, 10)
    assert await read_all(dut) == [0b0001]
    await cmd(dut, P.cmd_event(set_=0b10001))  # flags 0 and 4: not in the mask
    await ClockCycles(dut.clk, 10)
    assert await read_all(dut) == []
    await cmd(dut, P.cmd_event(set_=0b1000))
    await ClockCycles(dut.clk, 10)
    assert await read_all(dut) == [0b1000]
    assert (await cmd(dut, P.cmd_event_read()))[1] == 0b10001, "took flag 3 only"
    await cmd(dut, P.cmd_event(clear=0xFF))


@cocotb.test()
async def test_time16(dut):
    """TIME16 reads all 16 bits of the timer (IN TIMER stops at 255)."""
    await reset(dut)
    await cmd(dut, P.cmd_timer(0))
    await run(dut, [P.time16(), P.wait(1, 0), P.time16(), P.in_(P.X, 8), P.push(),
                    P.in_(P.Y, 8), P.push(), P.jmp(7)])
    await ClockCycles(dut.clk, 700)
    await FallingEdge(dut.clk)
    dut.ui_in.value = 1
    await ClockCycles(dut.clk, 10)
    dut.ui_in.value = 0
    x, y = await read_all(dut)
    assert 700 <= (x | y << 8) <= 715, x | y << 8


@cocotb.test()
async def test_match(dut):
    """MATCH runs the matcher on ISR without pushing: Z = a rule hit (SKIP Z /
    NZ), ISR stays unless clear."""
    await reset(dut)
    await cmd(dut, P.cmd_select(P.SM0))
    await cmd(dut, P.cmd_rule(0, 0x55))
    await cmd(dut, P.cmd_matcher())
    await run(dut, [P.set_(P.PINS, 0)] + byte_isr(0x55) + [
        P.match(), P.skip(P.SKIP_NZ), P.set_(P.PINS, 1),   # hit: pins 1
        P.push(),                                          # ISR kept
        P.mov(P.FRAME, P.X),                               # a new frame
    ] + byte_isr(0x12) + [
        P.match(clear=True), P.skip(P.SKIP_Z), P.set_(P.PINS, 3),  # no hit: pins 3
        P.push(),                                          # ISR cleared: 0
        P.jmp(14),
    ])
    await ClockCycles(dut.clk, 40)
    assert uo(dut) & 3 == 3
    assert await read_all(dut) == [0x55, 0x00]
    assert (await cmd(dut, P.cmd_match_read()))[1] & 15 == 0, "the new frame has no hit"
    for r in range(4):
        await cmd(dut, P.cmd_rule(r, 0, enable=False))


@cocotb.test()
async def test_wrap(dut):
    """WRAP: the instruction at top goes on at bottom with no JMP, so a loop
    runs every cycle; WRAP off runs past top."""
    await reset(dut)
    await cmd(dut, P.cmd_select(P.SM0))
    await cmd(dut, P.cmd_wrap(1, 3))
    await run(dut, [P.set_(P.PINS, 1), P.set_(P.PINS, 2), P.set_(P.PINS, 3),
                    P.set_(P.PINS, 4), P.set_(P.PINS, 7), P.jmp(5)])
    seen = []
    for _ in range(30):
        await FallingEdge(dut.clk)
        seen.append(uo(dut) & 7)
    assert 7 not in seen and 1 not in seen[5:], seen
    loop = seen[10:]
    for a, b in zip(loop, loop[1:]):
        assert b == {2: 3, 3: 4, 4: 2}[a], seen  # 2, 3, 4, 2, ... every cycle
    await cmd(dut, P.cmd_wrap())
    await ClockCycles(dut.clk, 10)
    assert uo(dut) & 7 == 7


# ---------------------------------------------------------------------------
# Sharing
# ---------------------------------------------------------------------------


@cocotb.test()
async def test_all_sms_share_memory(dut):
    """All four state machines fill RX buffers and one plays a TX ring while
    the host writes and reads elsewhere: every byte lands, none is lost."""
    await reset(dut)
    n = 48
    for i, sm in enumerate(SMS):
        await cmd(dut, P.cmd_select(sm))
        await cmd(dut, P.cmd_route(push_ch=P.MEM))
        await cmd(dut, P.cmd_rxbuf(0x100 * (i + 1), n))
        await run(dut, COUNT_PUSH, sm=sm, bank=i % 2)
        await cmd(dut, P.cmd_ctrl(0))
        await cmd(dut, P.cmd_ctrl(P.CTRL_SM_RST | P.CTRL_FIFO_CLR))
    await cmd(dut, P.cmd_select(15))
    await cmd(dut, P.cmd_ctrl(P.CTRL_RUN))
    rng = random.Random(7)
    data = [rng.getrandbits(8) for _ in range(32)]
    await mem_write(dut, 0x700, data)
    assert await mem_read(dut, 0x700, 32) == data
    await ClockCycles(dut.clk, 200)
    for i, sm in enumerate(SMS):
        assert await mem_read(dut, 0x100 * (i + 1), n) == list(range(n)), f"SM{i}"
        await cmd(dut, P.cmd_select(sm))
        assert (await dma(dut))["rx"] == n
        await cmd(dut, P.cmd_route())
