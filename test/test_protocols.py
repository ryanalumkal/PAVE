# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""UART, SPI and I2C programs, loaded and driven over each chip's SPI host
interface (port-level only, so this also runs on the gate-level netlist).

Runs on tb_pair.v: chip A on its own against software peers (link 0), then
chip A and chip B wired to each other (links 1-3).
"""

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

import pioemu as P
from bus_models import (
    BIT,
    I2cTargetModel,
    SpiTargetModel,
    UartMonitor,
    bit_of,
    i2c_controller_transaction,
    set_bit,
    spi_controller_transfer,
    uart_send,
)
from host_ops import Host, i2c_transaction, preload, start, stream, wait_idle
from spi_host import spi_ctrl, spi_idle, spi_status

LINK_NONE, LINK_I2C, LINK_UART, LINK_SPI = 0, 1, 2, 3


@cocotb.test()
async def test_assembler_matches_model(dut):
    """pioemu's self-contained encoder agrees with the reference model's encoders."""
    import random

    from pio_model import disasm, ds, encode, encode_mov, encode_pull, encode_push

    rng = random.Random(1)
    for _ in range(500):
        d, side = rng.randrange(8), rng.choice([None, 0, 1])
        sel, low = rng.randrange(8), rng.randrange(32)
        f = ds(d, side)
        assert P.ds(d, side) == f
        assert P.jmp(low, sel, d, side) == encode(0, sel, low, f)
        assert P.wait(sel & 1, low, d, side) == encode(1, (sel & 1) << 2, low, f)
        assert P.in_(sel, low, d, side) == encode(2, sel, low, f)
        assert P.out(sel, low, d, side) == encode(3, sel, low, f)
        assert P.set_(sel, low, d, side) == encode(7, sel, low, f)
        iff, blk, op = rng.randrange(2), rng.randrange(2), rng.randrange(4)
        assert P.push(iff, blk, d, side) == encode_push(iff, blk, f)
        assert P.pull(iff, blk, d, side) == encode_pull(iff, blk, f)
        assert P.mov(sel, low & 7, op, d, side) == encode_mov(sel, low & 7, op, f)
    for name, program in P.PROGRAMS.items():
        dut._log.info("%s (%d words):\n%s", name, len(program),
                      "\n".join(f"  {i:2d}  {w:04x}  {disasm(w)}" for i, w in enumerate(program)))


async def setup(tb, link=LINK_NONE):
    cocotb.start_soon(Clock(tb.clk, 10, unit="ns").start())
    tb.link.value = link
    tb.a_ui_ext.value = 0
    tb.b_ui_ext.value = 0
    tb.sda_pull.value = 0
    tb.usb_on.value = 0
    tb.usb_ext_oe.value = 0
    tb.usb_ext_dp.value = 0
    tb.usb_ext_dm.value = 0
    tb.usb_ext_pu.value = 0
    a = Host(tb.clk, tb.a_spi, tb.a_uio_out)
    b = Host(tb.clk, tb.b_spi, tb.b_uio_out)
    spi_idle(a)
    spi_idle(b)
    tb.rst_n.value = 0
    await ClockCycles(tb.clk, 5)
    tb.rst_n.value = 1
    await ClockCycles(tb.clk, 5)
    return a, b


def no_errors(*models):
    for m in models:
        assert not m.errors, f"{type(m).__name__}: {m.errors[:5]}"


# ---------------------------------------------------------------------------
# UART
# ---------------------------------------------------------------------------


@cocotb.test()
async def test_uart_tx(dut):
    """UART_TX sends 8N1 bytes at clk/10, back to back while the TX FIFO has data."""
    tb = dut
    a, _ = await setup(tb)
    mon = UartMonitor(tb.clk, lambda: bit_of(tb.a_uo_out, 0))
    cocotb.start_soon(mon.run())
    await start(a, P.UART_TX)
    await wait_idle(tb.clk, 2 * BIT)

    data = [0x55, 0x00, 0xFF, 0xA5, 0x3C, 0x81, 0x7E]
    await stream(a, data)
    await wait_idle(tb.clk, 11 * BIT)
    assert mon.bytes == data
    no_errors(mon)


@cocotb.test()
async def test_uart_rx(dut):
    """UART_RX receives 8N1 bytes at clk/10, including back-to-back frames."""
    tb = dut
    a, _ = await setup(tb)
    set_bit(tb.a_ui_ext, 0, 1)  # line idles high
    await start(a, P.UART_RX)
    await wait_idle(tb.clk, 2 * BIT)

    line = lambda v: set_bit(tb.a_ui_ext, 0, v)  # noqa: E731
    data = [0x55, 0x00, 0xFF, 0xA5]
    await uart_send(tb.clk, line, data)  # back to back; 4 bytes into the RX FIFO
    assert await stream(a, n_rx=4) == data
    data2 = [0x12, 0xC3, 0x01]
    await uart_send(tb.clk, line, data2, gap=3)
    assert await stream(a, n_rx=3) == data2


@cocotb.test()
async def test_uart_loopback(dut):
    """Chip A runs UART_TX, chip B runs UART_RX on the same line."""
    tb = dut
    a, b = await setup(tb, LINK_UART)
    mon = UartMonitor(tb.clk, lambda: bit_of(tb.a_uo_out, 0))
    cocotb.start_soon(mon.run())
    await start(a, P.UART_TX)  # line goes idle high first
    await wait_idle(tb.clk, 2 * BIT)
    await start(b, P.UART_RX)

    data = [0xDE, 0xAD, 0xBE, 0xEF]
    await stream(a, data)
    got = await stream(b, n_rx=len(data))
    assert got == data
    assert mon.bytes == data
    no_errors(mon)


# ---------------------------------------------------------------------------
# SPI
# ---------------------------------------------------------------------------


def a_spi_pins(tb):
    uo = int(tb.a_uo_out.value)
    return (uo >> 2) & 1, (uo >> 1) & 1, uo & 1  # cs_n, sck, mosi


@cocotb.test()
async def test_spi_controller(dut):
    """SPI_CONTROLLER (mode 0, clk/10) against a software target: full duplex, CS framing."""
    tb = dut
    a, _ = await setup(tb)
    replies = [0xC3, 0x5A, 0x01, 0x80, 0xFF]
    target = SpiTargetModel(tb.clk, lambda: a_spi_pins(tb), lambda v: set_bit(tb.a_ui_ext, 0, v), replies)
    cocotb.start_soon(target.run())
    await start(a, P.SPI_CONTROLLER)

    frame1 = [0x9F, 0x00, 0x42]
    await preload(a, P.spi_frame(frame1))
    got1 = await stream(a, n_rx=3)
    frame2 = [0xA5, 0x5A]
    await preload(a, P.spi_frame(frame2))
    got2 = await stream(a, n_rx=2)
    await wait_idle(tb.clk, 2 * BIT)

    assert target.frames == [frame1, frame2]
    assert got1 + got2 == replies
    no_errors(target)


@cocotb.test()
async def test_spi_controller_long_frame(dut):
    """A frame longer than the FIFOs: the host streams it in while reading replies."""
    tb = dut
    a, _ = await setup(tb)
    replies = [(0x11 * i) & 0xFF for i in range(1, 11)]
    target = SpiTargetModel(tb.clk, lambda: a_spi_pins(tb), lambda v: set_bit(tb.a_ui_ext, 0, v), list(replies))
    cocotb.start_soon(target.run())
    await start(a, P.SPI_CONTROLLER)

    data = list(range(0x30, 0x3A))
    got = await stream(a, P.spi_frame(data), n_rx=len(data))
    await wait_idle(tb.clk, 2 * BIT)
    assert target.frames == [data]
    assert got == replies
    no_errors(target)


@cocotb.test()
async def test_spi_target(dut):
    """SPI_TARGET answers a software mode-0 controller and captures MOSI."""
    tb = dut
    a, _ = await setup(tb)
    tb.a_ui_ext.value = 0b100  # CS_N high
    await start(a, P.SPI_TARGET)
    replies = [0x3C, 0xA5, 0x7E]
    await stream(a, replies)

    def set_pins(cs_n, sck, mosi):
        tb.a_ui_ext.value = (cs_n << 2) | (sck << 1) | mosi

    sent = [0x01, 0x80, 0xF0]
    miso = await spi_controller_transfer(tb.clk, set_pins, lambda: bit_of(tb.a_uo_out, 0), sent)
    assert miso == replies
    assert await stream(a, n_rx=3) == sent


@cocotb.test()
async def test_spi_loopback(dut):
    """Chip A runs SPI_CONTROLLER, chip B runs SPI_TARGET; both directions check out."""
    tb = dut
    a, b = await setup(tb, LINK_SPI)
    mon = SpiTargetModel(tb.clk, lambda: a_spi_pins(tb), lambda v: None)  # passive checker
    cocotb.start_soon(mon.run())
    await start(a, P.SPI_CONTROLLER)  # CS_N goes high first
    await wait_idle(tb.clk, BIT)
    await start(b, P.SPI_TARGET)
    replies = [0x10, 0x32, 0x54]
    await stream(b, replies)

    sent = [0xCA, 0xFE, 0x99]
    await preload(a, P.spi_frame(sent))
    got = await stream(a, n_rx=3)
    assert got == replies
    assert await stream(b, n_rx=3) == sent
    await wait_idle(tb.clk, 2 * BIT)
    assert mon.frames == [sent]
    no_errors(mon)


# ---------------------------------------------------------------------------
# I2C
# ---------------------------------------------------------------------------

ADDR = 0x52


def scl_of_a(tb):
    return bit_of(tb.a_uo_out, 1)


def sda_of(tb):
    return int(tb.sda.value)


def pull_sda(tb):
    return lambda low: setattr(tb.sda_pull, "value", int(bool(low)))


def check_scl(target):
    bad = [p for p in target.scl_periods if p != BIT]
    assert not bad, f"SCL periods inside bytes must be {BIT} cycles, saw {sorted(set(bad))}"


@cocotb.test()
async def test_i2c_controller_write_read(dut):
    """I2C_CONTROLLER against a software target: write, read with ACK/NACK, wrong address."""
    tb = dut
    a, _ = await setup(tb)
    target = I2cTargetModel(tb.clk, lambda: scl_of_a(tb), lambda: sda_of(tb), pull_sda(tb),
                            address=ADDR, read_data=[0xB7, 0x4E])
    cocotb.start_soon(target.run())
    await start(a, P.I2C_CONTROLLER)

    acks, _ = await i2c_transaction(a, [ADDR << 1, 0x10, 0x9C])
    assert acks == [True, True, True]

    acks, data = await i2c_transaction(a, [(ADDR << 1) | 1], reads=2)
    assert acks == [True]
    assert data == [0xB7, 0x4E]

    acks, _ = await i2c_transaction(a, [(ADDR + 1) << 1, 0x00])
    assert acks == [False, False], "nobody at that address: both bytes NACKed"
    await wait_idle(tb.clk, 2 * BIT)

    assert target.writes == [[0x10, 0x9C]]
    assert [len(t) for t in target.transactions] == [3, 3, 2]
    check_scl(target)
    no_errors(target)


@cocotb.test()
async def test_i2c_controller_long_write(dut):
    """A write longer than the FIFOs: the host streams the bitstream and drains the samples."""
    tb = dut
    a, _ = await setup(tb)
    target = I2cTargetModel(tb.clk, lambda: scl_of_a(tb), lambda: sda_of(tb), pull_sda(tb), address=ADDR)
    cocotb.start_soon(target.run())
    await start(a, P.I2C_CONTROLLER)

    payload = [0x00, 0xFF, 0x5A, 0xA5, 0x01, 0x80, 0x33, 0xCC]
    acks, _ = await i2c_transaction(a, [ADDR << 1] + payload)
    await wait_idle(tb.clk, 2 * BIT)
    assert all(acks) and len(acks) == 9
    assert target.writes == [payload]
    no_errors(target)


@cocotb.test()
async def test_i2c_controller_exact_bytes(dut):
    """8 bytes is 72 bits, a whole number of RX bytes: the controller returns
    exactly 9 bytes of samples (no extra flush byte), so the next transaction
    starts clean. Then a read right after it."""
    tb = dut
    a, _ = await setup(tb)
    target = I2cTargetModel(tb.clk, lambda: scl_of_a(tb), lambda: sda_of(tb), pull_sda(tb),
                            address=ADDR, read_data=[0x3C])
    cocotb.start_soon(target.run())
    await start(a, P.I2C_CONTROLLER)
    payload = [0x10, 0x00, 0xFF, 0x80, 0x01, 0x7E, 0xC3]
    acks, _ = await i2c_transaction(a, [ADDR << 1] + payload)
    assert acks == [True] * 8
    await wait_idle(tb.clk, 2 * BIT)
    assert await spi_status(a) & P.ST_RX_EMPTY, "a stray byte is left in the RX FIFO"
    acks, data = await i2c_transaction(a, [(ADDR << 1) | 1], reads=1)
    assert acks == [True] and data == [0x3C]
    assert target.writes == [payload]
    no_errors(target)


@cocotb.test()
async def test_i2c_target(dut):
    """I2C_TARGET receives from a software controller and ACKs every byte. It finds
    each STOP on its own: no re-arming between transactions."""
    tb = dut
    a, _ = await setup(tb)
    set_bit(tb.a_ui_ext, 1, 1)  # SCL idles high
    await start(a, P.I2C_TARGET)
    mon = I2cTargetModel(tb.clk, lambda: bit_of(tb.a_ui_ext, 1), lambda: sda_of(tb))
    cocotb.start_soon(mon.run())

    for writes in ([ADDR << 1, 0x10, 0x9C], [0x33, 0x00, 0xFF, 0x81]):
        acks = await i2c_controller_transaction(
            tb.clk, lambda v: set_bit(tb.a_ui_ext, 1, v), pull_sda(tb), lambda: sda_of(tb), writes)
        assert acks == [True] * len(writes)
        assert await stream(a, n_rx=len(writes)) == writes
    assert [[b for b, _ in t] for t in mon.transactions] == [[ADDR << 1, 0x10, 0x9C], [0x33, 0x00, 0xFF, 0x81]]
    no_errors(mon)


@cocotb.test()
async def test_i2c_target_repeated_start_and_stop(dut):
    """A repeated START mid-transaction restarts the address byte; a STOP in the
    middle of a byte is dropped without disturbing the next transaction."""
    tb = dut
    a, _ = await setup(tb)
    set_bit(tb.a_ui_ext, 1, 1)
    await start(a, P.I2C_TARGET)
    scl = lambda v: set_bit(tb.a_ui_ext, 1, v)  # noqa: E731

    # Write, repeated START, write, STOP
    first, second = [ADDR << 1, 0x01], [ADDR << 1, 0x7E, 0x80]
    acks = await i2c_controller_transaction(tb.clk, scl, pull_sda(tb), lambda: sda_of(tb), first, stop=False)
    assert await stream(a, n_rx=2) == first  # the RX FIFO holds 4: read as we go
    acks += await i2c_controller_transaction(tb.clk, scl, pull_sda(tb), lambda: sda_of(tb), second)
    assert acks == [True] * 5
    assert await stream(a, n_rx=3) == second

    # START, three bits, STOP: the partial byte is never pushed
    pull_sda(tb)(True)
    await ClockCycles(tb.clk, BIT // 2)
    scl(0)
    for bit in (1, 0, 0):
        await ClockCycles(tb.clk, 1)
        pull_sda(tb)(not bit)
        await ClockCycles(tb.clk, BIT // 2 - 1)
        scl(1)
        await ClockCycles(tb.clk, BIT // 2)
        scl(0)
    await ClockCycles(tb.clk, 1)
    pull_sda(tb)(True)
    await ClockCycles(tb.clk, BIT // 2 - 1)
    scl(1)
    await ClockCycles(tb.clk, BIT // 2)
    pull_sda(tb)(False)  # STOP
    await ClockCycles(tb.clk, 2 * BIT)
    assert await spi_status(a) & P.ST_RX_EMPTY

    writes = [ADDR << 1, 0x42]
    acks = await i2c_controller_transaction(tb.clk, scl, pull_sda(tb), lambda: sda_of(tb), writes)
    assert acks == [True, True]
    assert await stream(a, n_rx=2) == writes


@cocotb.test()
async def test_i2c_loopback(dut):
    """Chip A runs I2C_CONTROLLER, chip B runs I2C_TARGET on a shared open-drain SDA."""
    tb = dut
    a, b = await setup(tb, LINK_I2C)
    mon = I2cTargetModel(tb.clk, lambda: scl_of_a(tb), lambda: sda_of(tb))  # passive checker
    cocotb.start_soon(mon.run())
    await start(a, P.I2C_CONTROLLER)  # SCL and SDA go idle high first
    await wait_idle(tb.clk, BIT)
    await start(b, P.I2C_TARGET)

    for writes in ([ADDR << 1, 0x10, 0x9C], [ADDR << 1, 0x11]):
        acks, _ = await i2c_transaction(a, writes)
        assert acks == [True] * len(writes)
        assert await stream(b, n_rx=len(writes)) == writes
    assert [[b for b, _ in t] for t in mon.transactions] == [[ADDR << 1, 0x10, 0x9C], [ADDR << 1, 0x11]]
    check_scl(mon)
    no_errors(mon)


# ---------------------------------------------------------------------------
# Bit clock (WAIT BIT)
# ---------------------------------------------------------------------------


@cocotb.test()
async def test_uart_rx_bitclk(dut):
    """UART_RX_BITCLK at 37.5 cycles per bit (a fraction the fixed-timing
    programs can't do), from senders 3% fast and 3% slow, re-aligned on edges."""
    from cocotb.triggers import Timer

    from spi_host import spi_transfer

    tb = dut
    a, _ = await setup(tb)
    set_bit(tb.a_ui_ext, 0, 1)
    cycles = 37.5
    await spi_transfer(a, P.cmd_bitclk(cycles, resync_pin=0))
    await start(a, P.UART_RX_BITCLK)
    data = [0x55, 0x00, 0xFF, 0xA5]
    for err in (+0.03, -0.03):
        bit_ps = int(cycles * 10_000 / (1 + err))  # clk is 10 ns
        for byte in data:  # back to back: one stop bit
            for b in [0] + [(byte >> i) & 1 for i in range(8)] + [1]:
                set_bit(tb.a_ui_ext, 0, b)
                await Timer(bit_ps, unit="ps")
        got = await stream(a, n_rx=len(data))
        assert got == data, f"rate error {err:+.0%}: received {got}"


@cocotb.test()
async def test_uart_rx_bitclk_bad_stop_bit(dut):
    """UART_RX_BITCLK after frames whose stop bit is low (framing errors), each
    followed by a single bit of idle: it must wait for the line to return high
    before looking for the next start bit, so the frames that follow arrive
    intact. A bad frame's data bits are still pushed (there is no framing-error
    status). 0x00 with a low stop bit is a 10-bit break."""
    from cocotb.triggers import Timer

    from spi_host import spi_transfer

    tb = dut
    a, _ = await setup(tb)
    set_bit(tb.a_ui_ext, 0, 1)
    cycles = 37.5
    await spi_transfer(a, P.cmd_bitclk(cycles, resync_pin=0))
    await start(a, P.UART_RX_BITCLK)
    bit_ps = int(cycles * 10_000)  # clk is 10 ns

    async def send(byte, stop=1):
        for b in [0] + [(byte >> i) & 1 for i in range(8)] + [stop]:
            set_bit(tb.a_ui_ext, 0, b)
            await Timer(bit_ps, unit="ps")
        if not stop:  # one bit of idle, the least a sender can give
            set_bit(tb.a_ui_ext, 0, 1)
            await Timer(bit_ps, unit="ps")

    frames = [(0x55, 1), (0xA5, 0), (0x3C, 1), (0x00, 0), (0x81, 1), (0x7E, 1)]
    for byte, stop in frames:
        await send(byte, stop)
    got = await stream(a, n_rx=len(frames))
    assert got == [byte for byte, _ in frames], f"received {[hex(x) for x in got]}"


@cocotb.test()
async def test_uart_rx_bitclk_low_cycles_per_bit(dut):
    """UART_RX_BITCLK at 10 cycles per bit, from senders 2% fast and 2% slow.
    Bytes with no edges after the start bit (0x00, 0x80) are sampled from the start
    edge alone: the program must not re-align after the hardware already has, or every
    sample lands one cycle (a tenth of a bit) late and a fast sender's 0x00 reads 0x80
    (that version handled senders at most 1% fast at this rate; this one 2.5%)."""
    from cocotb.triggers import Timer

    from spi_host import spi_transfer

    tb = dut
    a, _ = await setup(tb)
    set_bit(tb.a_ui_ext, 0, 1)
    cycles = 10
    await spi_transfer(a, P.cmd_bitclk(cycles, resync_pin=0))
    await start(a, P.UART_RX_BITCLK)
    data = [0x74, 0x00, 0x80, 0x01]
    for err in (+0.02, -0.02):
        bit_ps = int(cycles * 10_000 / (1 + err))  # clk is 10 ns
        for byte in data:
            for b in [0] + [(byte >> i) & 1 for i in range(8)] + [1]:
                set_bit(tb.a_ui_ext, 0, b)
                await Timer(bit_ps, unit="ps")
            await Timer(4 * bit_ps, unit="ps")  # idle: time to drain the RX FIFO
        got = await stream(a, n_rx=len(data))
        assert got == data, f"rate error {err:+.1%}: received {[hex(x) for x in got]}"
