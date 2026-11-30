# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""Shared host-side library for the protocol emulator.

Runs unchanged on CPython (the cocotb tests import it) and on MicroPython (copy
it to the ESP32 next to host/esp32/pio_host.py). It has no dependencies.

Contents:
  - SPI host interface: command bytes, CTRL bits, status bits, payload builders
  - Assembler: one function per instruction, each taking delay= and side=
  - Programs: UART_TX, UART_RX, SPI_CONTROLLER, SPI_TARGET, I2C_CONTROLLER, I2C_TARGET
  - Framing: spi_frame(), i2c_frame(), i2c_decode()

Every program runs at a bit rate of clk/10 (one SCL / SCK / UART bit = 10 clock
cycles) and fits the 16-word instruction memory.

Pin numbers in the programs are state machine pins. Pin 0 can be an open-drain
line on uio[7] (PINDIRS[0] = 1); pin 1 is the side-set pin (uo_out[1]).

    Program         | Outputs                            | Inputs
    ----------------+------------------------------------+------------------------------
    UART_TX         | uo[0] TX                           |
    UART_RX         |                                    | ui[0] RX
    SPI_CONTROLLER  | uo[0] MOSI, uo[1] SCK, uo[2] CS_N  | ui[0] MISO
    SPI_TARGET      | uo[0] MISO                         | ui[0] MOSI, ui[1] SCK, ui[2] CS_N
    I2C_CONTROLLER  | uio[7] SDA (open drain), uo[1] SCL |
    I2C_TARGET      | uio[7] SDA (open drain)            | ui[1] SCL
"""

# ---------------------------------------------------------------------------
# SPI host interface (uio[3:0]: SCK, MISO, MOSI, CS_N; mode 0, MSB first)
# ---------------------------------------------------------------------------

CMD_STATUS = 0x00
CMD_WRITE_IMEM = 0x10
CMD_WRITE_TX = 0x20
CMD_READ_RX = 0x30
CMD_CTRL = 0x40

CTRL_RUN = 1 << 0
CTRL_STEP = 1 << 1
CTRL_SM_RST = 1 << 2
CTRL_FIFO_CLR = 1 << 3

# Status byte: {running, tx_full, tx_empty, rx_full, rx_empty, tx_ovf, rx_udf, 1}
ST_RUNNING = 1 << 7
ST_TX_FULL = 1 << 6
ST_TX_EMPTY = 1 << 5
ST_RX_FULL = 1 << 4
ST_RX_EMPTY = 1 << 3
ST_TX_OVF = 1 << 2
ST_RX_UDF = 1 << 1
ST_MARKER = 1 << 0
STATUS_AFTER_RESET = ST_TX_EMPTY | ST_RX_EMPTY | ST_MARKER  # 0x29

FIFO_DEPTH = 4


def cmd_status():
    return [CMD_STATUS]


def cmd_ctrl(bits):
    return [CMD_CTRL | (bits & 0xF)]


def cmd_write_imem(addr, words):
    payload = [CMD_WRITE_IMEM | (addr & 0xF)]
    for word in words:
        payload += [(word >> 8) & 0xFF, word & 0xFF]
    return payload


def cmd_write_tx(data):
    return [CMD_WRITE_TX] + [d & 0xFF for d in data]


def cmd_read_rx(n):
    """Reply bytes [1:] are the popped RX bytes (0x00 for each read while empty)."""
    return [CMD_READ_RX] + [0x00] * n


# ---------------------------------------------------------------------------
# Instruction encoding: [15:13] op, [12:8] delay/side-set, [7:5] sel, [4:0] low
#   delay/side-set: [12] side-set enable, [11] side value (pin 1), [10:8] delay
# ---------------------------------------------------------------------------

OP_JMP, OP_WAIT, OP_IN, OP_OUT, OP_PUSH, OP_MOV, OP_IRQ, OP_SET = range(8)


def ds(delay=0, side=None):
    """Delay/side-set field: delay 0-7 extra cycles, side 0/1 drives pin 1."""
    assert 0 <= delay <= 7, "delay is 0-7 cycles"
    field = delay
    if side is not None:
        field |= 0x10 | ((side & 1) << 3)
    return field


def encode(op, sel=0, low=0, field=0):
    return ((op & 7) << 13) | ((field & 0x1F) << 8) | ((sel & 7) << 5) | (low & 0x1F)


IMEM_DEPTH = 16
BIT_CYCLES = 10  # clk cycles per protocol bit

# Field values
PINS, X, Y, NULL, PINDIRS, PC, ISR, OSR = 0, 1, 2, 3, 4, 5, 6, 7  # SET/OUT/IN/MOV operands
ALWAYS, NOT_X, X_DEC, NOT_Y, Y_DEC, X_NE_Y = 0, 1, 2, 3, 4, 5      # JMP conditions
MOV_NONE, MOV_INVERT, MOV_BITREV = 0, 1, 2


# ---------------------------------------------------------------------------
# Assembler: one function per instruction, each taking delay= and side=
# ---------------------------------------------------------------------------


def jmp(addr, cond=ALWAYS, delay=0, side=None):
    return encode(OP_JMP, cond, addr, ds(delay, side))


def wait(pol, pin, delay=0, side=None):
    """WAIT pol, GPIO pin: stall until pin == pol."""
    return encode(OP_WAIT, (pol & 1) << 2, pin, ds(delay, side))


def in_(src, count, delay=0, side=None):
    return encode(OP_IN, src, count, ds(delay, side))


def out(dest, count, delay=0, side=None):
    return encode(OP_OUT, dest, count, ds(delay, side))


def push(iff=0, blk=1, delay=0, side=None):
    return encode(OP_PUSH, ((iff & 1) << 1) | (blk & 1), 0, ds(delay, side))


def pull(ife=0, blk=1, delay=0, side=None):
    return encode(OP_PUSH, 0b100 | ((ife & 1) << 1) | (blk & 1), 0, ds(delay, side))


def mov(dest, src, op=MOV_NONE, delay=0, side=None):
    """MOV dest, src with op (MOV_INVERT / MOV_BITREV)."""
    return encode(OP_MOV, dest, ((op & 3) << 3) | (src & 7), ds(delay, side))


def set_(dest, value, delay=0, side=None):
    return encode(OP_SET, dest, value, ds(delay, side))


def padded(program):
    """Fill the rest of IMEM with JMP-to-self so stale words can never run."""
    assert len(program) <= IMEM_DEPTH, f"program is {len(program)} words, IMEM holds {IMEM_DEPTH}"
    return program + [jmp(i) for i in range(len(program), IMEM_DEPTH)]


# ---------------------------------------------------------------------------
# UART, 8N1, LSB first, 1 bit = 10 clk
# ---------------------------------------------------------------------------

# Host: write data bytes to the TX FIFO. Back-to-back bytes have a 1-bit stop.
UART_TX = [
    set_(PINS, 1),              # 0: line idles high
    pull(),                     # 1: wait for a byte
    set_(PINS, 0, delay=7),     # 2: start bit (8 cycles here + 2 below)
    set_(X, 7, delay=1),        # 3:   8 data bits
    out(PINS, 1, delay=7),      # 4: data bit, LSB first (8 cycles + JMP 2)
    jmp(4, X_DEC, delay=1),     # 5
    set_(PINS, 1, delay=7),     # 6: stop bit (8 cycles + JMP + PULL)
    jmp(1),                     # 7
]

# Host: read received bytes from the RX FIFO (dropped if it is full).
# Samples each bit in its middle: 15 cycles after the start bit's falling edge,
# then every 10 cycles. Waits for the stop bit (line high) before re-arming.
UART_RX = [
    wait(0, 0),                 # 0: start bit
    set_(X, 7, delay=7),        # 1
    mov(ISR, NULL, delay=4),    # 2: middle of data bit 0 is 14 cycles after WAIT completes
    in_(PINS, 1, delay=7),      # 3: sample (IN shifts left, so the byte arrives reversed)
    jmp(3, X_DEC, delay=1),     # 4: 10 cycles per bit
    mov(ISR, ISR, MOV_BITREV),  # 5: LSB first -> normal bit order
    push(blk=0),                # 6
    wait(1, 0),                 # 7: stop bit / idle
    jmp(0),                     # 8
]


# ---------------------------------------------------------------------------
# SPI mode 0 (CPOL=0, CPHA=0), MSB first, SCK = clk/10
# ---------------------------------------------------------------------------

# Host: write spi_frame(data) to the TX FIFO. Each data byte is sent on MOSI and
# the byte read on MISO at the same time goes to the RX FIFO (blocking, so SCK
# pauses if the host falls behind). CS_N is low for the whole frame.
SPI_CONTROLLER = [
    set_(PINS, 0b100),          # 0: CS_N high, SCK low, MOSI low
    pull(),                     # 1: byte count - 1
    out(Y, 8),                  # 2
    set_(PINS, 0b000),          # 3: CS_N low
    pull(),                     # 4: next byte
    mov(OSR, OSR, MOV_BITREV),  # 5: OUT shifts LSB first, so reverse for MSB first
    set_(X, 7),                 # 6
    out(PINS, 1, delay=4, side=0),  # 7: MOSI = bit, SCK low for 5 cycles
    in_(PINS, 1, delay=3, side=1),  # 8: SCK rises, sample MISO
    jmp(7, X_DEC),              # 9: SCK high for 5 cycles
    push(side=0),               # 10: SCK low, received byte -> RX FIFO
    jmp(4, Y_DEC),              # 11
    set_(PINS, 0b100),          # 12: CS_N high
    jmp(1),                     # 13
]

# Host: preload the TX FIFO with the bytes to answer with (0x00 once it runs
# dry); bytes received on MOSI go to the RX FIFO. A frame must be whole bytes.
# Needs ~8 clk after the last SCK fall of a byte before the next byte's first
# rise (SPI_CONTROLLER leaves 10).
SPI_TARGET = [
    wait(0, 2),                 # 0: first CS_N fall
    pull(blk=0),                # 1: next reply byte (OSR stays 0 if the FIFO is empty)
    mov(OSR, OSR, MOV_BITREV),  # 2: MSB first
    set_(X, 7),                 # 3
    out(PINS, 1),               # 4: MISO = bit (before the rising edge)
    wait(1, 1),                 # 5: SCK high
    in_(PINS, 1),               # 6: sample MOSI
    wait(0, 1),                 # 7: SCK low
    jmp(4, X_DEC),              # 8
    push(blk=0),                # 9
    jmp(1),                     # 10
]


# ---------------------------------------------------------------------------
# I2C, SCL = clk/10, SDA open drain on uio[7]
# ---------------------------------------------------------------------------

# Host: write i2c_frame(...) to the TX FIFO. The program sends START, clocks out
# the packed bitstream (data bits and the ACK slots), then sends STOP. Every
# bit it samples on SDA (at each SCL rise) goes to the RX FIFO, so the host gets
# the target's ACKs and any read data back; decode with i2c_decode().
I2C_CONTROLLER = [
    set_(PINS, 1, side=1),          # 0: SDA released, SCL high (idle)
    set_(PINDIRS, 1),               # 1: SDA is open drain on uio[7]
    pull(),                         # 2: bit count - 1
    out(Y, 8),                      # 3
    set_(PINS, 0, delay=3, side=1),  # 4: START: SDA falls while SCL is high
    pull(ife=1, side=0),            # 5: SCL low; refill OSR every 8 bits
    out(PINS, 1, delay=3),          # 6: SDA = bit while SCL is low
    in_(PINS, 1, delay=2, side=1),  # 7: SCL rises, sample SDA
    push(iff=1),                    # 8: every 8 sampled bits -> RX FIFO
    jmp(5, Y_DEC),                  # 9: 10 cycles per bit
    set_(PINS, 0, delay=3, side=0),  # 10: STOP: SCL low, SDA low,
    set_(PINS, 0, delay=3, side=1),  # 11:   SCL high,
    set_(PINS, 1, delay=3, side=1),  # 12:   SDA rises while SCL is high
    push(),                         # 13: flush the leftover sampled bits (bus is idle)
    jmp(2),                         # 14
]

# Receive-only target that ACKs every byte (including the address) and pushes
# each received byte, address first, into the RX FIFO. It does not detect STOP,
# so its host re-arms it between transactions with CTRL_REARM.
I2C_TARGET = [
    set_(PINS, 1),              # 0: SDA released
    set_(PINDIRS, 1),           # 1: SDA open drain on uio[7]; reads see the line
    wait(0, 0),                 # 2: START: SDA falls (SCL is high)
    wait(0, 1),                 # 3: SCL low
    set_(Y, 7),                 # 4
    wait(1, 1),                 # 5: SCL high
    in_(PINS, 1),               # 6: sample SDA
    wait(0, 1),                 # 7: SCL low
    jmp(5, Y_DEC),              # 8
    set_(PINS, 0),              # 9: ACK: pull SDA low
    wait(1, 1),                 # 10
    wait(0, 1),                 # 11
    set_(PINS, 1),              # 12: release SDA
    push(blk=0),                # 13
    jmp(4),                     # 14
]

CTRL_REARM = 0b0101  # CTRL arg: reset the state machine and run


# ---------------------------------------------------------------------------
# Host-side framing
# ---------------------------------------------------------------------------


def spi_frame(data):
    """TX FIFO bytes for one SPI_CONTROLLER frame (1-256 bytes)."""
    assert 1 <= len(data) <= 256
    return [len(data) - 1] + [d & 0xFF for d in data]


def i2c_bits(writes=(), reads=0):
    """Bitstream for one I2C transaction: each written byte (MSB first) followed
    by a released ACK slot, then `reads` released bytes, each followed by the
    controller's ACK (0), except the last, which gets NACK (1)."""
    bits = []
    for byte in writes:
        bits += [(byte >> i) & 1 for i in range(7, -1, -1)] + [1]
    for n in range(reads):
        bits += [1] * 8 + [1 if n == reads - 1 else 0]
    return bits


def i2c_frame(writes=(), reads=0):
    """TX FIFO bytes for one I2C_CONTROLLER transaction, and how many RX FIFO
    bytes it returns. The bitstream is packed LSB first (OUT shifts right)."""
    bits = i2c_bits(writes, reads)
    assert 1 <= len(bits) <= 256, "a transaction is at most 28 bytes"
    packed = []
    for i in range(0, len(bits), 8):
        chunk = bits[i : i + 8]
        packed.append(sum(b << n for n, b in enumerate(chunk)))
    return [len(bits) - 1] + packed, len(bits) // 8 + 1


def i2c_decode(rx_bytes, n_writes, n_reads=0):
    """Split the sampled bits returned by I2C_CONTROLLER into per-byte results.

    Returns (write_acks, read_bytes): write_acks[i] is True when the target
    ACKed written byte i; read_bytes are the bytes read from the target.
    """
    nbits = 9 * (n_writes + n_reads)
    full, rest = divmod(nbits, 8)
    assert len(rx_bytes) == full + 1, f"expected {full + 1} RX bytes, got {len(rx_bytes)}"
    bits = []
    for byte in rx_bytes[:full]:  # IN shifts left: first sampled bit is bit 7
        bits += [(byte >> i) & 1 for i in range(7, -1, -1)]
    last = rx_bytes[full]  # partial: `rest` bits in the low bits
    bits += [(last >> i) & 1 for i in range(rest - 1, -1, -1)]

    frames = [bits[9 * i : 9 * i + 9] for i in range(n_writes + n_reads)]
    acks = [frame[8] == 0 for frame in frames[:n_writes]]
    reads = [sum(b << (7 - i) for i, b in enumerate(frame[:8])) for frame in frames[n_writes:]]
    return acks, reads


PROGRAMS = {
    "uart_tx": UART_TX,
    "uart_rx": UART_RX,
    "spi_controller": SPI_CONTROLLER,
    "spi_target": SPI_TARGET,
    "i2c_controller": I2C_CONTROLLER,
    "i2c_target": I2C_TARGET,
}

for _name, _program in PROGRAMS.items():
    assert len(_program) <= IMEM_DEPTH, f"{_name} is {len(_program)} words"
