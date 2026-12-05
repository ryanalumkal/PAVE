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
cycles) and fits the 32-word instruction memory.

Output pins reset high (0xFF), the idle level of every line here except SPI SCK.
Inputs pass through a 2-flop synchronizer, so a program sees them 2 cycles late;
the timing below allows for that, including chip-to-chip round trips.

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
CMD_WRITE_IMEM_HI = 0x50  # WRITE_IMEM starting at 16 + arg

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
    """WRITE_IMEM from addr (0-31); the address wraps at 32."""
    addr &= IMEM_DEPTH - 1
    payload = [(CMD_WRITE_IMEM_HI if addr >= 16 else CMD_WRITE_IMEM) | (addr & 0xF)]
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


IMEM_DEPTH = 32
BIT_CYCLES = 10  # clk cycles per protocol bit

# Field values
PINS, X, Y, NULL, PINDIRS, PC, ISR, OSR = 0, 1, 2, 3, 4, 5, 6, 7  # SET/OUT/IN/MOV operands
ALWAYS, NOT_X, X_DEC, NOT_Y, Y_DEC, X_NE_Y, PIN0, PIN1 = range(8)  # JMP conditions
# PIN0 / PIN1: jump if state machine pin 0 / pin 1 is high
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
# WAIT sees the edge 3 cycles after it happens (2-flop synchronizer + 1).
UART_RX = [
    wait(0, 0),                 # 0: start bit
    set_(X, 7, delay=7),        # 1
    mov(ISR, NULL, delay=2),    # 2: middle of data bit 0 is 12 cycles after WAIT completes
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
    set_(PINS, 0b000, delay=5),  # 3: CS_N low; first SCK rise 14 cycles later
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
# MISO moves to the next bit right after MOSI is sampled, 6 cycles after the
# SCK rise (1 cycle after the fall at clk/10). Between bytes it needs the next
# byte's first rise at least 13 cycles after the last one, ~8 clk after the
# last fall (SPI_CONTROLLER leaves 10), and the first rise of a frame at least
# 10 cycles after CS_N falls (SPI_CONTROLLER leaves 14).
SPI_TARGET = [
    wait(0, 2),                 # 0: first CS_N fall
    pull(blk=0),                # 1: next reply byte (OSR stays 0 if the FIFO is empty)
    mov(OSR, OSR, MOV_BITREV),  # 2: MSB first
    set_(X, 7),                 # 3
    out(PINS, 1),               # 4: MISO = first bit, before its rising edge
    wait(0, 1),                 # 5: SCK low
    wait(1, 1),                 # 6: SCK high
    in_(PINS, 1),               # 7: sample MOSI
    jmp(11, X_DEC),             # 8: more bits in this byte
    push(blk=0),                # 9: byte done
    jmp(1),                     # 10
    out(PINS, 1),               # 11: MISO = next bit
    jmp(5),                     # 12
]


# ---------------------------------------------------------------------------
# I2C, SCL = clk/10, SDA open drain on uio[7]
# ---------------------------------------------------------------------------

# Host: write i2c_frame(...) to the TX FIFO. The program sends START, clocks out
# the packed bitstream (data bits and the ACK slots), then sends STOP. Every
# bit it samples on SDA goes to the RX FIFO, so the host gets the target's ACKs
# and any read data back; decode with i2c_decode().
#
# SDA is sampled 4 cycles after the SCL rise, at the end of SCL high, so a
# target that drives its ACK a few cycles after SCL falls (another chip, seen
# through both synchronizers) is still read correctly. Pins reset high, so the
# bus starts idle: SCL high, SDA released.
I2C_CONTROLLER = [
    set_(PINDIRS, 1),               # 0: SDA is open drain on uio[7]
    pull(),                         # 1: bit count - 1
    out(Y, 8),                      # 2
    set_(PINS, 0, delay=3, side=1),  # 3: START: SDA falls while SCL is high
    jmp(5, side=0),                 # 4: SCL falls
    pull(ife=1),                    # 5: refill OSR every 8 bits (SCL low)
    out(PINS, 1, delay=2),          # 6: SDA = bit while SCL is low
    push(iff=1, delay=3, side=1),   # 7: SCL rises; every 8 sampled bits -> RX FIFO
    in_(PINS, 1),                   # 8: sample SDA at the end of SCL high
    jmp(5, Y_DEC, side=0),          # 9: SCL falls; 10 cycles per bit
    set_(PINS, 0, delay=3),         # 10: STOP: SDA low while SCL is low,
    set_(PINS, 0, delay=3, side=1),  # 11:   SCL high,
    set_(PINS, 1, delay=3, side=1),  # 12:   SDA rises while SCL is high
    push(),                         # 13: flush the last sampled bits (bus is idle)
    jmp(1),                         # 14
]

# Receive-only target that ACKs every byte (including the address) and pushes
# each received byte, address first, into the RX FIFO. While SCL is high on
# bits 1-7 of a byte it watches SDA, so it follows the bus on its own:
#   - STOP (SDA rises while SCL is high): back to idle, waiting for a START
#   - repeated START (SDA falls while SCL is high): starts a new address byte
# STOP and START are normally sent after an ACK, i.e. during bit 1 of the next
# byte, which is watched. Bit 8 isn't watched: the ACK has to be on SDA before
# the next SCL rise, which leaves no time for polling (a controller that aborts
# a byte with a STOP on its 8th bit confuses the target until the next START).
# Started mid-transaction, it waits for the next START. SDA must change at
# least 1 clk after SCL falls (I2C_CONTROLLER waits 2).
I2C_TARGET = [
    set_(PINDIRS, 1),           # 0: SDA open drain on uio[7] (pins reset high: released)
    wait(1, 0),                 # 1: IDLE: SDA high,
    wait(0, 0),                 # 2:   then falls
    jmp(5, PIN1),               # 3:   while SCL is high: START
    jmp(1),                     # 4
    wait(0, 1),                 # 5: START: SCL low
    set_(Y, 7),                 # 6: next byte: 8 bits
    wait(1, 1),                 # 7: bit: SCL high
    jmp(20, NOT_Y),             # 8: 8th bit?
    jmp(15, PIN0),              # 9: SDA high?
    in_(NULL, 1),               # 10: received 0
    jmp(13, PIN1),              # 11: SCL still high: watch SDA
    jmp(7, Y_DEC),              # 12: SCL low: next bit
    jmp(1, PIN0),               # 13: SDA rose while SCL high: STOP
    jmp(11),                    # 14
    in_(PINS, 1),               # 15: received 1
    jmp(18, PIN1),              # 16: SCL still high: watch SDA
    jmp(7, Y_DEC),              # 17: SCL low: next bit
    jmp(16, PIN0),              # 18: SDA still high: keep watching
    jmp(5),                     # 19: SDA fell while SCL high: repeated START
    in_(PINS, 1),               # 20: 8th bit
    wait(0, 1),                 # 21: SCL low
    set_(PINS, 0),              # 22: ACK (pull SDA low)
    wait(1, 1),                 # 23: ACK clock high
    wait(0, 1),                 # 24:   and low
    set_(PINS, 1),              # 25: release SDA
    push(blk=0),                # 26: byte -> RX FIFO
    jmp(6),                     # 27
]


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
    bytes it returns (one per 8 sampled bits, rounded up). The bitstream is
    packed LSB first (OUT shifts right)."""
    bits = i2c_bits(writes, reads)
    assert 1 <= len(bits) <= 256, "a transaction is at most 28 bytes"
    packed = []
    for i in range(0, len(bits), 8):
        chunk = bits[i : i + 8]
        packed.append(sum(b << n for n, b in enumerate(chunk)))
    return [len(bits) - 1] + packed, (len(bits) + 7) // 8


def i2c_decode(rx_bytes, n_writes, n_reads=0):
    """Split the sampled bits returned by I2C_CONTROLLER into per-byte results.

    Returns (write_acks, read_bytes): write_acks[i] is True when the target
    ACKed written byte i; read_bytes are the bytes read from the target.
    """
    nbits = 9 * (n_writes + n_reads)
    n_bytes = (nbits + 7) // 8
    assert len(rx_bytes) == n_bytes, f"expected {n_bytes} RX bytes, got {len(rx_bytes)}"
    full = n_bytes - 1
    rest = nbits - 8 * full  # 1-8 bits in the last byte
    bits = []
    for byte in rx_bytes[:full]:  # IN shifts left: first sampled bit is bit 7
        bits += [(byte >> i) & 1 for i in range(7, -1, -1)]
    last = rx_bytes[full]  # `rest` bits in the low bits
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
