# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""MicroPython (ESP32 / ESP32-S3) driver for the protocol emulator's SPI host interface.

Needs pioemu.py (host/pioemu.py) on the board. The interface is SPI mode 0,
MSB first, and the chip samples SCK with its own clock, so the SPI clock must
be at most clk/8. With the DE1-SoC rig at 1 MHz (SW[1:0] = 00) use 100 kHz.

    from machine import Pin, SPI
    from pio_host import PioHost
    import pioemu as P

    spi = SPI(2, baudrate=100_000, polarity=0, phase=0,
              sck=Pin(12), mosi=Pin(11), miso=Pin(13))
    chip = PioHost(spi, Pin(10))
    print(hex(chip.status()))          # 0x29 after reset
    chip.load(P.UART_TX)
    chip.write_tx(b"hi")
"""

import time

from machine import Pin

import pioemu as P


class FifoError(Exception):
    pass


class PioHost:
    """One chip on a shared SPI bus, selected by its own CS_N pin."""

    def __init__(self, spi, cs):
        self.spi = spi
        self.cs = cs
        self.cs.init(Pin.OUT, value=1)

    def xfer(self, data):
        """One CS_N-low transaction; returns the bytes read on MISO."""
        tx = bytes(data)
        rx = bytearray(len(tx))
        self.cs.value(0)
        self.spi.write_readinto(tx, rx)
        self.cs.value(1)
        return rx

    # ---- Commands ------------------------------------------------------------

    def status(self):
        """Status byte, and clears the sticky TX_OVF / RX_UDF flags."""
        return self.xfer(P.cmd_status())[0]

    def ctrl(self, bits):
        """CTRL: bits = P.CTRL_RUN | P.CTRL_STEP | P.CTRL_SM_RST | P.CTRL_FIFO_CLR."""
        return self.xfer(P.cmd_ctrl(bits))[0]

    def write_imem(self, addr, words):
        return self.xfer(P.cmd_write_imem(addr, words))[0]

    def clkdiv(self, divisor):
        """Run the state machine at clk / divisor (1 = full speed)."""
        return self.xfer(P.cmd_clkdiv(divisor))[0]

    def write_tx(self, data):
        """Push bytes into the TX FIFO (a byte sent while it is full is dropped)."""
        return self.xfer(P.cmd_write_tx(data))[0]

    def read_rx(self, n):
        """Pop n bytes from the RX FIFO (0x00 for each read while it is empty)."""
        return list(self.xfer(P.cmd_read_rx(n))[1:])

    # ---- Helpers -------------------------------------------------------------

    def reset(self):
        """Halt, reset the state machine and flush both FIFOs (the program stays)."""
        self.ctrl(P.CTRL_SM_RST | P.CTRL_FIFO_CLR)
        self.status()  # clear the sticky flags

    def load(self, program):
        """Write a program (padded to 32 words) and run it from address 0."""
        self.write_imem(0, P.padded(program))
        self.ctrl(P.CTRL_SM_RST | P.CTRL_RUN)

    def stream(self, tx=(), n_rx=0, timeout_ms=2000):
        """Feed the TX FIFO and drain n_rx bytes from the RX FIFO, never writing
        into a full FIFO or reading an empty one."""
        tx, rx = list(tx), []
        start = time.ticks_ms()
        while tx or len(rx) < n_rx:
            if time.ticks_diff(time.ticks_ms(), start) > timeout_ms:
                raise FifoError("timeout: %d TX bytes unsent, %d/%d RX bytes" % (len(tx), len(rx), n_rx))
            st = self.status()
            if st & (P.ST_TX_OVF | P.ST_RX_UDF):
                raise FifoError("FIFO error, status 0x%02x" % st)
            if tx and not st & P.ST_TX_FULL:
                n = min(len(tx), P.FIFO_DEPTH if st & P.ST_TX_EMPTY else 1)
                self.write_tx(tx[:n])
                tx = tx[n:]
            if len(rx) < n_rx and not st & P.ST_RX_EMPTY:
                rx += self.read_rx(1)
        return rx

    def preload(self, frame):
        """Halt, fill the TX FIFO with up to FIFO_DEPTH bytes of a frame, resume, then
        send at most one more, so the program never waits on the host mid-frame
        (exact clk/10 timing). Returns the rest of the frame to stream()."""
        self.ctrl(0)
        self.write_tx(frame[: P.FIFO_DEPTH])
        self.ctrl(P.CTRL_RUN)
        if len(frame) > P.FIFO_DEPTH:
            self.write_tx(frame[P.FIFO_DEPTH : P.FIFO_DEPTH + 1])
        return frame[P.FIFO_DEPTH + 1 :]

    def i2c_transaction(self, writes=(), reads=0):
        """One I2C_CONTROLLER transaction; returns (write_acks, read_bytes)."""
        frame, n_rx = P.i2c_frame(writes, reads)
        rest = self.preload(frame)
        rx = self.stream(rest, n_rx)
        return P.i2c_decode(rx, len(writes), reads)

    def spi_transfer(self, data):
        """One SPI_CONTROLLER frame; returns the bytes read on MISO."""
        frame = P.spi_frame(data)
        rest = self.preload(frame)
        return self.stream(rest, len(data))
