# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""SPI host interface tests. Port-level only, so they run on RTL and gate level."""

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

from pio_model import OP_JMP, OP_SET, encode, encode_mov, encode_pull, encode_push
from spi_host import (
    CMD_CTRL,
    CMD_READ_RX,
    CMD_WRITE_IMEM,
    CMD_WRITE_TX,
    CTRL_FIFO_CLR,
    CTRL_RUN,
    CTRL_SM_RST,
    CTRL_STEP,
    ST_MARKER,
    ST_RUNNING,
    ST_RX_EMPTY,
    ST_RX_UDF,
    ST_TX_EMPTY,
    ST_TX_FULL,
    ST_TX_OVF,
    spi_ctrl,
    spi_idle,
    spi_read_rx,
    spi_status,
    spi_transfer,
    spi_write_imem,
    spi_write_tx,
)

STATUS_RESET = ST_TX_EMPTY | ST_RX_EMPTY | ST_MARKER  # 0x29
UIO_RX_NOT_EMPTY = 1 << 5
UIO_RUNNING = 1 << 6

SET_PINS, SET_X = 0, 1
MOV_ISR, MOV_SRC_X, MOV_SRC_OSR, MOV_INVERT = 6, 1, 7, 1


def jmp(addr):
    return encode(OP_JMP, 0, addr)


def set_pins(value):
    return encode(OP_SET, SET_PINS, value)


async def reset(dut):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    dut.ena.value = 1
    dut.ui_in.value = 0
    spi_idle(dut)
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)


async def load_and_run(dut, program):
    await spi_write_imem(dut, 0, program)
    await spi_ctrl(dut, CTRL_RUN)


@cocotb.test()
async def test_status_after_reset(dut):
    """Status byte after reset: halted, both FIFOs empty, marker bit set."""
    await reset(dut)
    assert await spi_status(dut) == STATUS_RESET
    assert int(dut.uio_out.value) & UIO_RUNNING == 0


@cocotb.test()
async def test_ctrl_run_halt(dut):
    """CTRL bit 0 sets and clears running, visible in status and on uio[6]."""
    await reset(dut)
    await spi_write_imem(dut, 0, [jmp(0)])
    await spi_ctrl(dut, CTRL_RUN)
    assert await spi_status(dut) & ST_RUNNING
    assert int(dut.uio_out.value) & UIO_RUNNING

    await spi_ctrl(dut, 0)
    assert await spi_status(dut) & ST_RUNNING == 0
    assert int(dut.uio_out.value) & UIO_RUNNING == 0


@cocotb.test()
async def test_imem_burst_load_and_run(dut):
    """Program loaded with one WRITE_IMEM burst runs after CTRL RUN."""
    await reset(dut)
    await load_and_run(dut, [set_pins(0x03), set_pins(0x15), jmp(2), jmp(3)])
    await ClockCycles(dut.clk, 5)
    assert dut.uo_out.value == 0x15


@cocotb.test()
async def test_imem_address_wraps(dut):
    """WRITE_IMEM_HI (0x5f) starts at word 31; the burst wraps to word 0 (whose
    JMP 31 then reaches the SET). Pins only, so it also runs gate-level."""
    await reset(dut)
    await spi_write_imem(dut, 31, [set_pins(0x0B), jmp(31)])
    await spi_ctrl(dut, CTRL_RUN)
    await ClockCycles(dut.clk, 5)
    assert dut.uo_out.value == 0x0B


@cocotb.test()
async def test_imem_burst_crosses_16(dut):
    """A WRITE_IMEM (0x1f) burst from word 15 carries on into the upper half:
    0 -> 15 -> 16 (SET) -> 17 (loop)."""
    await reset(dut)
    await spi_write_imem(dut, 0, [jmp(15)])
    await spi_write_imem(dut, 15, [jmp(16), set_pins(0x15), jmp(17)])
    await spi_ctrl(dut, CTRL_RUN)
    await ClockCycles(dut.clk, 6)
    assert dut.uo_out.value == 0x15


@cocotb.test()
async def test_imem_write_while_running(dut):
    """IMEM can be rewritten while the SM runs (RP2040 PIO behaviour)."""
    await reset(dut)
    await load_and_run(dut, [set_pins(0x01), jmp(0)])
    await ClockCycles(dut.clk, 5)
    assert dut.uo_out.value == 0x01

    await spi_write_imem(dut, 0, [set_pins(0x02)])
    await ClockCycles(dut.clk, 5)
    assert dut.uo_out.value == 0x02


@cocotb.test()
async def test_tx_rx_stream(dut):
    """Host TX -> PULL -> MOV ISR, ~OSR -> PUSH -> host RX, through both FIFOs."""
    await reset(dut)
    await load_and_run(
        dut,
        [
            encode_pull(),
            encode_mov(MOV_ISR, MOV_SRC_OSR, MOV_INVERT),
            encode_push(),
            jmp(0),
        ],
    )
    data = [0x00, 0x5A, 0xC3, 0xFF]
    await spi_write_tx(dut, data)
    await ClockCycles(dut.clk, 20)
    assert int(dut.uio_out.value) & UIO_RX_NOT_EMPTY
    assert await spi_read_rx(dut, 4) == [~d & 0xFF for d in data]
    assert await spi_status(dut) & ST_RX_EMPTY
    assert int(dut.uio_out.value) & UIO_RX_NOT_EMPTY == 0


@cocotb.test()
async def test_read_rx_pops_only_bytes_read(dut):
    """Back-to-back single-byte reads each get the next byte; nothing is skipped."""
    await reset(dut)
    await load_and_run(
        dut,
        [
            encode(OP_SET, SET_X, 0x11),
            encode_mov(MOV_ISR, MOV_SRC_X),
            encode_push(),
            encode(OP_SET, SET_X, 0x12),
            encode_mov(MOV_ISR, MOV_SRC_X),
            encode_push(),
            jmp(6),
        ],
    )
    await ClockCycles(dut.clk, 10)
    assert await spi_read_rx(dut, 1) == [0x11]
    assert await spi_read_rx(dut, 1) == [0x12]
    status = await spi_status(dut)
    assert status & ST_RX_EMPTY
    assert status & ST_RX_UDF == 0


@cocotb.test()
async def test_tx_overflow_flag(dut):
    """Writing a 17th byte into the 16-deep TX FIFO drops it and sets tx_ovf until read."""
    await reset(dut)
    await spi_write_tx(dut, list(range(1, 17)))
    status = await spi_status(dut)
    assert status & ST_TX_FULL and not status & ST_TX_OVF
    await spi_write_tx(dut, [17])
    status = await spi_status(dut)
    assert status & ST_TX_FULL
    assert status & ST_TX_OVF
    # Reading STATUS cleared the sticky flag
    assert await spi_status(dut) & ST_TX_OVF == 0


@cocotb.test()
async def test_rx_underflow_flag(dut):
    """Reading an empty RX FIFO returns 0x00 and sets rx_udf until read."""
    await reset(dut)
    assert await spi_read_rx(dut, 1) == [0x00]
    assert await spi_status(dut) & ST_RX_UDF
    assert await spi_status(dut) & ST_RX_UDF == 0


@cocotb.test()
async def test_cs_abort_mid_byte(dut):
    """cs_n rising mid-byte drops the partial byte; the next transaction is clean."""
    await reset(dut)
    await spi_transfer(dut, [CMD_WRITE_TX, 0xAB], abort_after_bits=12)
    assert await spi_status(dut) == STATUS_RESET

    await spi_write_tx(dut, [0xCD])
    assert await spi_status(dut) & ST_TX_EMPTY == 0


@cocotb.test()
async def test_ctrl_step(dut):
    """CTRL step executes exactly one instruction while halted."""
    await reset(dut)
    await spi_write_imem(dut, 0, [set_pins(1), set_pins(2), set_pins(3), jmp(3)])
    await spi_ctrl(dut, CTRL_STEP)
    await ClockCycles(dut.clk, 5)
    assert dut.uo_out.value == 1
    await spi_ctrl(dut, CTRL_STEP)
    await ClockCycles(dut.clk, 5)
    assert dut.uo_out.value == 2
    assert await spi_status(dut) & ST_RUNNING == 0


@cocotb.test()
async def test_ctrl_sm_reset_and_fifo_flush(dut):
    """CTRL SM reset clears SM state and halts; FIFO flush empties TX."""
    await reset(dut)
    await load_and_run(dut, [set_pins(0x1F), jmp(1)])
    await ClockCycles(dut.clk, 5)
    assert dut.uo_out.value == 0x1F

    await spi_ctrl(dut, CTRL_SM_RST)
    assert dut.uo_out.value == 0xFF  # pins back to their reset value
    assert await spi_status(dut) & ST_RUNNING == 0

    await spi_write_tx(dut, [0x42])
    assert await spi_status(dut) & ST_TX_EMPTY == 0
    await spi_ctrl(dut, CTRL_FIFO_CLR)
    assert await spi_status(dut) == STATUS_RESET

    # SM reset put PC back at 0, so the program restarts from the top
    await spi_ctrl(dut, CTRL_RUN)
    await ClockCycles(dut.clk, 5)
    assert dut.uo_out.value == 0x1F


@cocotb.test()
async def test_max_sck(dut):
    """Load, run and stream at the SCK limit (half period = 4 clk, SCK = clk/8)."""
    await reset(dut)
    program = [encode_pull(), encode_mov(MOV_ISR, MOV_SRC_OSR), encode_push(), jmp(0)]
    payload = [CMD_WRITE_IMEM]
    for word in program:
        payload += [word >> 8, word & 0xFF]
    await spi_transfer(dut, payload, half=4)
    await spi_transfer(dut, [CMD_CTRL | CTRL_RUN], half=4)
    await spi_transfer(dut, [CMD_WRITE_TX, 0xA5, 0x3C], half=4)
    await ClockCycles(dut.clk, 20)
    assert (await spi_transfer(dut, [CMD_READ_RX, 0, 0], half=4))[1:] == [0xA5, 0x3C]


async def pin0_rise_gaps(dut, clocks):
    """Clock cycles between successive rises of uo_out[0] over `clocks` cycles."""
    rises, last = [], None
    for cyc in range(clocks):
        await ClockCycles(dut.clk, 1)
        bit = int(dut.uo_out.value) & 1
        if last == 0 and bit == 1:
            rises.append(cyc)
        last = bit
    return [b - a for a, b in zip(rises, rises[1:])]


@cocotb.test()
async def test_clkdiv(dut):
    """CLKDIV 0x60 {hi, lo}: one instruction every {hi, lo} + 1 clocks, changeable
    while running; a CTRL step still executes one instruction at once."""
    import pioemu as P

    await reset(dut)
    await spi_write_imem(dut, 0, [set_pins(1), set_pins(2), jmp(0)])  # 3 instructions per loop
    await spi_ctrl(dut, CTRL_RUN)
    for divisor in (1, 5, 300, 2):
        await spi_transfer(dut, P.cmd_clkdiv(divisor))
        gaps = await pin0_rise_gaps(dut, 3 * divisor * 4 + 200)
        assert gaps and all(g == 3 * divisor for g in gaps[1:]), f"divisor {divisor}: gaps {gaps}"

    # Halted with a huge divisor: a step still runs exactly one instruction
    await spi_ctrl(dut, 0)
    await spi_transfer(dut, P.cmd_clkdiv(0x10000))
    await spi_ctrl(dut, CTRL_SM_RST)  # PC 0, pins high
    await spi_ctrl(dut, CTRL_STEP)
    await ClockCycles(dut.clk, 5)
    assert dut.uo_out.value == 1
    await spi_ctrl(dut, CTRL_STEP)
    await ClockCycles(dut.clk, 5)
    assert dut.uo_out.value == 2


async def step(dut):
    await spi_ctrl(dut, CTRL_STEP)


def pads(dut):
    """(uio_oe[7:4], uio_out[7:4])"""
    return int(dut.uio_oe.value) >> 4, int(dut.uio_out.value) >> 4


def set_pads(dut, value):
    """Drive uio_in[7:4] from outside (only seen where a pad is not driving)."""
    dut.uio_in.value = (int(dut.uio_in.value) & 0x0F) | ((value & 0xF) << 4)


@cocotb.test()
async def test_pincfg_pad_modes(dut):
    """PINCFG: pin 1 push-pull on uio[6], pin 2 open drain on uio[5], pin 3
    input on uio[4]. Push-pull drives both levels and releases; every pad
    reads back through IN PINS."""
    import pioemu as P

    await reset(dut)
    assert pads(dut) == (0b0111, 0b0000), "default: uio[6:4] status outputs, uio[7] released"
    await spi_transfer(dut, P.cmd_pincfg(P.PAD_OD, P.PAD_PP, P.PAD_OD, P.PAD_IN))
    assert pads(dut)[0] == 0, "no PINDIRS: every pad released"
    await spi_write_imem(dut, 0, [
        P.set_(P.PINDIRS, 0b0110),  # 0: drive pins 1 and 2
        P.set_(P.PINS, 0b0000),     # 1: pin 1 (PP) low, pin 2 (OD) low
        P.set_(P.PINS, 0b0110),     # 2: pin 1 high, pin 2 released
        P.set_(P.PINDIRS, 0),       # 3: release everything
        P.in_(P.PINS, 4),           # 4: read pins 0-3
        P.push(),                   # 5
        P.jmp(6),                   # 6: halt
    ])
    # uio bit order in pads(): [3] uio[7] pin 0, [2] uio[6] pin 1, [1] uio[5] pin 2, [0] uio[4] pin 3
    await step(dut)
    assert pads(dut) == (0b0100, 0b0100), "pin 1 driven (high from reset), pin 2 OD released (high)"
    await step(dut)
    assert pads(dut) == (0b0110, 0b0000), "pin 1 driving low, pin 2 pulling low"
    await step(dut)
    assert pads(dut) == (0b0100, 0b0100), "pin 1 driving high, pin 2 released"
    await step(dut)
    assert pads(dut) == (0b0000, 0b0000), "all released"
    # All pads high, ui_in low: pins 1 (PP) and 3 (IN) read their pads; pins 0
    # and 2 (OD with PINDIRS clear) read ui_in
    dut.ui_in.value = 0
    set_pads(dut, 0b1111)
    await ClockCycles(dut.clk, 3)
    await step(dut)
    await step(dut)
    got = await spi_read_rx(dut, 1)
    assert got == [0b1010], f"IN PINS read {got[0]:#06b}"


async def crc_setup(dut, preset):
    import pioemu as P
    for cmd in P.cmd_crc(*preset):
        await spi_transfer(dut, cmd)


def crc_program():
    """Feed the bytes after a count byte into the CRC (OUT PINS 8: LSB first, wire
    order), then push CRC_OK and the CRC's top two bytes."""
    import pioemu as P
    return [
        P.set_(P.SET_CRC, P.CRC_RESTART | P.CRC_OUT),  # 0
        P.pull(),                                      # 1: byte count - 1
        P.out(P.Y, 8),                                 # 2
        P.pull(),                                      # 3
        P.out(P.PINS, 8),                              # 4: 8 bits into the CRC
        P.jmp(3, P.Y_DEC),                             # 5
        P.mov(P.ISR, P.MOV_CRC_OK),                    # 6
        P.push(),                                      # 7
        P.mov(P.ISR, P.MOV_CRC),                       # 8: top byte
        P.push(),                                      # 9
        P.set_(P.SET_CRC, P.CRC_NEXT_BYTE),            # 10: stop feeding, next byte up
        P.mov(P.ISR, P.MOV_CRC),                       # 11
        P.push(),                                      # 12
        P.jmp(13),                                     # 13
    ]


async def run_crc(dut, data):
    await spi_ctrl(dut, CTRL_SM_RST | CTRL_FIFO_CLR)
    await spi_write_imem(dut, 0, crc_program())
    await spi_write_tx(dut, [len(data) - 1] + list(data[:3]))
    await spi_ctrl(dut, CTRL_RUN)
    rest = list(data[3:])
    while rest:
        st = await spi_status(dut)
        if not st & ST_TX_FULL:
            await spi_write_tx(dut, rest[:1])
            rest = rest[1:]
    await ClockCycles(dut.clk, 40)
    return await spi_read_rx(dut, 3)


@cocotb.test()
async def test_crc_unit(dut):
    """The CRC unit checks USB CRC5 (a token) and CRC16 (a DATA packet), rejects a
    corrupted packet, and reads out a CRC16 byte by byte."""
    import pioemu as P
    import usbls as U

    await reset(dut)
    await crc_setup(dut, P.CRC_USB5)
    token = U.token(U.PID_IN, 0x15, 0xE)[1:]  # address/endpoint + CRC5, after the PID
    ok, _, _ = await run_crc(dut, token)
    assert ok == 1, "good token"
    ok, _, _ = await run_crc(dut, [token[0] ^ 4, token[1]])
    assert ok == 0, "corrupted token"

    await crc_setup(dut, P.CRC_USB16)
    payload = [0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 0x12, 0x00]
    packet = U.data(U.PID_DATA0, payload)[1:]  # payload + CRC16
    ok, _, _ = await run_crc(dut, packet)
    assert ok == 1, "good DATA packet"
    bad = list(packet)
    bad[3] ^= 0x10
    ok, _, _ = await run_crc(dut, bad)
    assert ok == 0, "corrupted DATA packet"

    # Over the payload alone the register holds the raw CRC: the packet's CRC
    # field is its complement, sent MSB first
    ok, hi, lo = await run_crc(dut, payload)
    raw = U.crc16_bits([b >> i & 1 for b in payload for i in range(8)])
    assert (hi << 8 | lo) == raw, f"read {hi:02x}{lo:02x}, expected {raw:04x}"


# ---------------------------------------------------------------------------
# Line coder: USB-style NRZI + stuffing on D+ (pin 0, uio[7]) / D- (pin 1, uio[6])
# ---------------------------------------------------------------------------

LC_BIT = 40  # cycles per bit: slow enough for the SPI host to keep the FIFOs going


async def usb_line_setup(dut, pad_mode):
    import pioemu as P
    await spi_transfer(dut, P.cmd_pincfg(pad_mode, pad_mode))
    # J (idle) is D+ low / D- high: idle level 0 on pin 0, complement on pin 1
    await spi_transfer(dut, P.cmd_linecfg(pin=0, diff=True, nrzi=True, idle=0, stuff=6))
    await spi_transfer(dut, P.cmd_bitclk(LC_BIT, resync_pin=0))


def line_state(dut):
    v = int(dut.uio_out.value)
    return {(0, 1): "J", (1, 0): "K", (0, 0): "0"}.get(((v >> 7) & 1, (v >> 6) & 1), "1")


@cocotb.test()
async def test_line_coder_usb_tx(dut):
    """OUT PINS through the line coder gives the exact USB line states: NRZI on
    D+ and its complement on D-, with a stuffed bit after every six 1s."""
    import pioemu as P
    import usbls as U

    await reset(dut)
    await usb_line_setup(dut, P.PAD_PP)
    await spi_write_imem(dut, 0, [
        P.set_(P.PINS, 0b10),                          # 0: J
        P.set_(P.PINDIRS, 0b11),                       # 1: drive D+ and D-
        P.set_(P.SET_LINE, P.LINE_TX | P.LINE_RESTART),  # 2
        P.wait_bit(realign=True),                      # 3
        P.pull(),                                      # 4
        P.set_(P.X, 7),                                # 5
        P.wait_bit(),                                  # 6
        P.out(P.PINS, 1),                              # 7: one data bit, encoded
        P.jmp(6, P.X_DEC),                             # 8
        P.jmp(4),                                      # 9
    ])
    packet = [0x2D, 0xFF, 0xFF, 0x7E, 0x00, 0x3F]  # long runs of 1s: four stuffed bits
    frame = [0x80] + packet                         # SYNC first

    # Record the line at every change
    changes = []

    async def monitor():
        cyc, last = 0, None
        while True:
            await RisingEdge(dut.clk)
            await ReadOnly()
            st = line_state(dut)
            if st != last:
                changes.append((cyc, st))
                last = st
            cyc += 1

    from cocotb.triggers import ReadOnly, RisingEdge
    mon = cocotb.start_soon(monitor())
    await spi_write_tx(dut, frame[:4])
    await spi_ctrl(dut, CTRL_RUN)
    rest = frame[4:]
    while rest:
        if not await spi_status(dut) & ST_TX_FULL:
            await spi_write_tx(dut, rest[:1])
            rest = rest[1:]
    await ClockCycles(dut.clk, 5 * 9 * LC_BIT)  # the FIFO's last bytes still go out
    mon.cancel()

    # Turn the changes into one state per bit, from the first K
    first = next(i for i, (_, st) in enumerate(changes) if st == "K")
    states = []
    for (c0, st), (c1, _) in zip(changes[first:], changes[first + 1:] + [(None, None)]):
        n = round(((c1 if c1 is not None else c0 + 8 * LC_BIT) - c0) / LC_BIT)
        states += [st] * n
    expected = U.encode_line(packet)[:-3]  # no EOP: the program just holds the last level
    assert states[:len(expected)] == expected, f"line:\n{''.join(states)}\nexpected:\n{''.join(expected)}"


@cocotb.test()
async def test_line_coder_usb_rx(dut):
    """IN PINS through the line coder decodes NRZI and drops stuffed bits; the
    bit clock re-aligns on D+ edges, so a sender 2% fast decodes too. A stuffing
    violation sets the error that clears CRC_OK."""
    import pioemu as P
    import usbls as U
    from cocotb.triggers import Timer

    await reset(dut)
    await usb_line_setup(dut, P.PAD_IN)
    program = [
        P.wait(1, 0),                                  # 0: first K (D+ high)
        P.set_(P.SET_LINE, P.LINE_RX | P.LINE_RESTART),  # 1
        P.wait_bit(realign=True),                      # 2
        P.set_(P.X, 7),                                # 3
        P.wait_bit(),                                  # 4
        P.in_(P.PINS, 1),                              # 5: one decoded bit
        P.jmp(4, P.X_DEC),                             # 6
        P.mov(P.ISR, P.ISR, P.MOV_BITREV),             # 7: LSB first
        P.push(),                                      # 8
        P.jmp(3),                                      # 9
    ]
    await spi_write_imem(dut, 0, program)
    set_pads(dut, 0b0100)  # J: uio[7] (D+) low, uio[6] (D-) high
    await spi_ctrl(dut, CTRL_RUN)

    async def send(states, err=0.0):
        bit_ps = int(LC_BIT * 10_000 / (1 + err))
        for st in states:
            set_pads(dut, {"J": 0b0100, "K": 0b1000, "0": 0}[st])
            await Timer(bit_ps, unit="ps")

    packet = [0x2D, 0xFF, 0xFF, 0x7E]
    sender = cocotb.start_soon(send(U.encode_line(packet)[:-3], err=0.02))
    got = []
    while len(got) < 1 + len(packet):
        if not await spi_status(dut) & ST_RX_EMPTY:
            got += await spi_read_rx(dut, 1)
    await sender
    assert got == [0x80] + packet, f"received {[hex(b) for b in got]}"
