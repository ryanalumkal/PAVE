# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""Host-side operations over a chip's SPI host interface, shared by the
protocol tests (tb_pair) and the DE1-SoC rig tests (tb_de1soc)."""

from cocotb.triggers import ClockCycles

import pioemu as P
from pioemu import FIFO_DEPTH
from spi_host import (
    CTRL_RUN,
    CTRL_SM_RST,
    ST_RX_EMPTY,
    ST_RX_UDF,
    ST_TX_EMPTY,
    ST_TX_FULL,
    ST_TX_OVF,
    spi_ctrl,
    spi_read_rx,
    spi_status,
    spi_write_imem,
    spi_write_tx,
)


class Host:
    """SPI host pins of one chip, shaped like the `dut` spi_host.py expects:
    clk (the chip's clock), uio_in (4-bit {SCK, -, MOSI, CS_N}), uio_out (MISO on bit 2)."""

    def __init__(self, clk, uio_in, uio_out):
        self.clk, self.uio_in, self.uio_out = clk, uio_in, uio_out


async def start(host, program):
    """Load a program and run it from address 0 with fresh state."""
    await spi_write_imem(host, 0, P.padded(program))
    await spi_ctrl(host, CTRL_SM_RST | CTRL_RUN)


async def stream(host, tx=(), n_rx=0, max_polls=400):
    """Feed the TX FIFO and drain the RX FIFO over one SPI port until done.

    Only writes while there is room and only reads while there is data, so
    nothing is dropped; fails on TX overflow / RX underflow or timeout.
    """
    tx, rx = list(tx), []
    for _ in range(max_polls):
        if not tx and len(rx) >= n_rx:
            break
        st = await spi_status(host)
        assert not st & (ST_TX_OVF | ST_RX_UDF), f"FIFO error, status {st:#04x}"
        if tx and not st & ST_TX_FULL:
            n = min(len(tx), 4 if st & ST_TX_EMPTY else 1)
            await spi_write_tx(host, tx[:n])
            tx = tx[n:]
        if len(rx) < n_rx and not st & ST_RX_EMPTY:
            rx += await spi_read_rx(host, 1)
    else:
        raise AssertionError(f"timed out: {len(tx)} TX bytes unsent, {len(rx)}/{n_rx} RX bytes read")
    return rx


async def preload(host, frame):
    """Halt, fill the TX FIFO, then resume, so the program doesn't wait on the
    (slower) SPI host mid-frame and the bit timing is exact. A fifth byte is
    sent straight after resuming: the first PULL has made room by then, and it
    lands long before the program needs it."""
    assert len(frame) <= FIFO_DEPTH + 1, "the TX FIFO's worth, plus one sent right after resuming"
    await spi_ctrl(host, 0)  # halt (no reset)
    await spi_write_tx(host, frame[:FIFO_DEPTH])
    await spi_ctrl(host, CTRL_RUN)
    if frame[FIFO_DEPTH:]:
        st = await spi_write_tx(host, frame[FIFO_DEPTH:])
        assert not st & ST_TX_FULL


async def wait_idle(clk, cycles):
    await ClockCycles(clk, cycles)


async def i2c_transaction(host, writes=(), reads=0):
    """Run one I2C_CONTROLLER transaction. Short ones (frame fits the TX FIFO)
    are preloaded so SCL runs at exactly clk/10; longer ones are streamed and
    SCL stretches low whenever the host falls behind."""
    frame, n_rx = P.i2c_frame(writes, reads)
    if len(frame) <= 5:
        await preload(host, frame)
        frame = []
    rx = await stream(host, frame, n_rx=n_rx)
    return P.i2c_decode(rx, len(writes), reads)
