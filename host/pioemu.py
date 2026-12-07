# SPDX-FileCopyrightText: © 2026 Ryan Neil Alumkal
# SPDX-License-Identifier: Apache-2.0
"""Shared host-side library for the protocol emulator.

Runs unchanged on CPython (the cocotb tests import it) and on MicroPython (copy
it to the ESP32 next to host/esp32/pio_host.py). It has no dependencies.

Contents:
  - SPI host interface: command bytes, CTRL bits, status bits, payload builders
  - Assembler: one function per instruction, each taking delay= and side=
  - Programs: UART_TX, UART_RX, SPI_CONTROLLER, SPI_TARGET, I2C_CONTROLLER, I2C_TARGET,
    and uart_tx_program() / uart_rx_program() for other UART frame formats
  - Framing: spi_frame(), i2c_frame(), i2c_decode(), uart_tx_bytes(), uart_rx_decode()
  - Driver helpers (generators of SPI transactions): run(), arun(), fifo_stream(), load()

More protocols, each a module of its own: usbpio (low-speed USB), canpio
(CAN), jtagpio (JTAG), swdpio (SWD), ps2pio (PS/2), ethpio (Manchester-coded
Ethernet frames).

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
CMD_CLKDIV = 0x60  # then {hi, lo}: one instruction every {hi, lo} + 1 clocks
CMD_AUX = 0x70     # | 0 seed {hi, lo}, 1 RAND mask, 2 jitter mask, 3 timer prescaler,
                   #   4 matcher setup, 5 readback only, 6 timeout {hi, lo}, 7 timeout
                   #   prescaler, 8-11 matcher rule 0-3; data
                   #   bytes return {tripped rules, hit rules} (see cmd_rule())
CMD_PINCFG = 0x80  # then {pin3, pin2, pin1, pin0} pad modes, 2 bits each
CMD_EVENT = 0x81   # then {set, clear}: global event flags; replies are the flags
CMD_SYNC = 0x82    # then the barrier mask; replies {released[3:0], arrived[3:0]}
CMD_CHAN = 0x83    # then channels to flush; replies {full[3:0], empty[3:0]}
CMD_MEM_ADDR = 0x84   # then {hi, lo}: the host's data memory address (0-2047)
CMD_MEM_WRITE = 0x85  # then data bytes, written at the address, which counts on
CMD_MEM_READ = 0x86   # each data byte returns the byte at the address, which counts on
CMD_LINECFG = 0xB0  # then 2 bytes: line coder setup bits 7:0, 11:8
CMD_CRC = 0xA0     # | 0 polynomial, 1 start value, 2 check value; then 4 bytes, MSB first
                   #   (one setup per block, shared by its two state machines; no reset)
CMD_BITCLK = 0x90  # | {resync enable, pin}, then {hi, lo}: bit clock period in quarter cycles
CMD_SMCFG = 0xC0   # then 1 byte: [2:0] pin base, [6,4:3] IMEM bank, [5] FIFO transactions
CMD_PINCTL = 0xC1  # then 1 byte: [2:0] side-set pin, [3] release PINDIRS while halted, [4] input map on
CMD_INMAP = 0xC2   # then 3 bytes, LSB first: SM pin i reads physical pin map[3i+2:3i]
CMD_ROUTE = 0xC3   # then 1 byte: PUSH to / PULL from a byte channel or memory buffer instead of the FIFOs
CMD_RXBUF = 0xC4   # then 4 bytes: base {hi, lo}, {ring, len[10:8]}, len[7:0]: the RX buffer
CMD_TXBUF = 0xC5   # the same for the TX buffer
CMD_DMASTAT = 0xC6  # data bytes return the buffers' counts and marks (see cmd_dma_status())
CMD_WRAP = 0xC7    # then {enable, bottom}, top: zero-overhead loop
CMD_OWNER = 0xD0   # then 1 or 2 bytes: pin k is driven by SM {second[k], first[k]}
CMD_SELECT = 0xE0  # | mask: the state machines later commands go to (bit k = SM k);
                   #   a following byte returns the IRQ flags {block 1, block 0}
CMD_EXEC = 0xF0    # then {hi, lo}: the selected state machines run this instruction once
                   #   (each has its own EXEC register; a pending one refuses a new EXEC);
                   #   each data byte replies {refused[3:0], pending[3:0]}
CMD_EXEC_STATUS = 0xF1  # each data byte replies {refused[3:0], pending[3:0]}, then clears refused

# Four state machines in two blocks (SM0-SM1 block 0, SM2-SM3 block 1; each
# block has its own 256-word instruction memory (eight banks of 32) and four
# IRQ flags; eight global event flags, a barrier and four byte channels are
# shared by all four). SELECT
# picks which ones the per-state-machine commands (WRITE_IMEM, WRITE_TX,
# READ_RX, CTRL, CLKDIV, BITCLK, CRC, LINECFG, SMCFG, EXEC) go to; STATUS and
# READ_RX read the lowest-numbered selected one.
SM0, SM1, SM2, SM3 = 1, 2, 4, 8
SM_BOTH = SM0 | SM1          # block 0
SM_BLOCK1 = SM2 | SM3
SM_ALL = 15


def block_sms(block):
    """(first, second, both) SELECT masks of a block's state machines."""
    return (SM0, SM1, SM_BOTH) if block == 0 else (SM2, SM3, SM_BLOCK1)

# Pad modes (PINCFG): state machine pin k (0-3) can use pad uio[7-k]
PAD_OFF, PAD_PP, PAD_OD, PAD_IN = range(4)  # status output / push-pull / open drain / input
PINCFG_RESET = PAD_OD  # pin 0 open drain (I2C SDA on uio[7]), pins 1-3 off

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

FIFO_DEPTH = 16


def cmd_status():
    return [CMD_STATUS]


def cmd_ctrl(bits):
    return [CMD_CTRL | (bits & 0xF)]


def cmd_select(mask):
    """Send later per-state-machine commands to the state machines in mask
    (SM0 | SM1 | SM2 | SM3; sticky; SM0 after reset)."""
    return [CMD_SELECT | (mask & 15)]


def cmd_smcfg(base=0, bank=None, txn=False):
    """Pin base (state machine pin i is physical pin (i + base) mod 8), home
    IMEM bank (0-7; by default SM0 runs bank 0 and SM1 bank 1: WRITE_IMEM
    writes it and a CTRL reset starts there) and FIFO transactions (SET FIFO)
    of the selected state machine(s)."""
    assert bank in range(8), "give the bank: SMCFG sets every field"
    return [CMD_SMCFG, (base & 7) | ((bank & 3) << 3) | (int(bool(txn)) << 5) | ((bank >> 2) << 6)]


def cmd_pinctl(side_pin=1, release_on_halt=False, in_map=False):
    """Side-set pin (a state machine pin, 1 after reset); release_on_halt: the
    state machine's PINDIRS read as 0 while it is halted, so the pads it
    drives let go (and drive again when it runs); in_map: inputs come through
    the INMAP table instead of the pin base rotation."""
    return [CMD_PINCTL, (side_pin & 7) | (int(bool(release_on_halt)) << 3) | (int(bool(in_map)) << 4)]


def cmd_inmap(pins):
    """Input map: state machine pin i reads physical pin pins[i] (8 entries;
    takes effect with cmd_pinctl(in_map=True))."""
    assert len(pins) == 8 and all(0 <= p < 8 for p in pins)
    m = sum(p << (3 * i) for i, p in enumerate(pins))
    return [CMD_INMAP, m & 0xFF, (m >> 8) & 0xFF, (m >> 16) & 0xFF]


MEM = "mem"  # cmd_route() target: the state machine's buffer in the data memory


def cmd_route(push_ch=None, pull_ch=None):
    """Byte channels: the selected state machine's PUSHes go to channel push_ch
    (0-3) instead of its RX FIFO, and/or its PULLs come from channel pull_ch
    instead of its TX FIFO. MEM instead of a channel: its RX / TX buffer in the
    data memory (cmd_rxbuf(), cmd_txbuf()). None: its own FIFO."""
    v = 0
    if push_ch == MEM:
        v |= 0x08
    elif push_ch is not None:
        v |= (push_ch & 3) | 4
    if pull_ch == MEM:
        v |= 0x80
    elif pull_ch is not None:
        v |= ((pull_ch & 3) << 4) | 0x40
    return [CMD_ROUTE, v]


DMEM_SIZE = 2048  # bytes of shared data memory


def _buf(cmd, base, length, ring):
    assert 0 <= base < DMEM_SIZE and 1 <= length <= DMEM_SIZE
    n = length % DMEM_SIZE  # 2048 is sent as 0
    return [cmd, base >> 8, base & 0xFF, (0x80 if ring else 0) | (n >> 8), n & 0xFF]


def cmd_rxbuf(base, length, ring=False):
    """RX buffer of the selected state machine(s): with cmd_route(push_ch=MEM),
    PUSH writes ISR to data memory base, base + 1, ... Full after length bytes
    (a blocking PUSH waits; the host empties it with cmd_rxbuf() again or CTRL
    FIFO flush), or with ring=True it wraps round and never fills (a capture
    that keeps the last length bytes). Restarts the count and mark at 0."""
    return _buf(CMD_RXBUF, base, length, ring)


def cmd_txbuf(base, length, ring=False):
    """TX buffer: with cmd_route(pull_ch=MEM), PULL takes data memory base,
    base + 1, ... Empty after length bytes, or with ring=True it plays them
    round and round (a pattern generator). Write the data (cmd_mem_write())
    before this: it restarts the count, mark and the byte read ahead."""
    return _buf(CMD_TXBUF, base, length, ring)


def cmd_dma_status():
    """8 reply bytes; dma_status(reply) decodes them."""
    return [CMD_DMASTAT] + [0x00] * 8


def dma_status(reply):
    """{rx, rx_mark, rx_wrapped, timed_out, tx, tx_mark} from cmd_dma_status()'s
    reply: bytes pushed to / pulled from the buffers, and their marks (SET FIFO
    commit / rewind act on them as on the FIFOs)."""
    r = reply[1:9]
    return {"rx": ((r[0] & 15) << 8) | r[1], "rx_mark": ((r[2] & 15) << 8) | r[3],
            "rx_wrapped": bool(r[0] & 0x80), "timed_out": bool(r[0] & 0x40),
            "tx": ((r[4] & 15) << 8) | r[5], "tx_mark": ((r[6] & 15) << 8) | r[7]}


def cmd_mem_addr(addr):
    """Set the host's data memory address (0-2047), for cmd_mem_write() / cmd_mem_read()."""
    return [CMD_MEM_ADDR, (addr >> 8) & 7, addr & 0xFF]


def cmd_mem_write(data):
    """Write bytes to the data memory at the host's address, which counts on."""
    return [CMD_MEM_WRITE] + [d & 0xFF for d in data]


def cmd_mem_read(n):
    """Reply bytes [1:] are n bytes of the data memory from the host's address,
    which counts on. Send cmd_mem_addr() as a transaction of its own first."""
    return [CMD_MEM_READ] + [0x00] * n


def cmd_wrap(bottom=None, top=None):
    """WRAP: a non-jumping instruction at word top (this bank) goes on at word
    bottom instead of top + 1, so a loop costs no JMP (RP2040's .wrap). No
    arguments: off."""
    if bottom is None:
        return [CMD_WRAP, 0x00, 0x1F]
    return [CMD_WRAP, 0x80 | (bottom & 31), top & 31]


def cmd_timeout(ticks, prescale=0):
    """Timeout for TMO: T is set ticks (1-65535) ticks after TMO 1, one tick
    every 2^prescale (0-7) state machine cycles. Two commands; send both."""
    return [[CMD_AUX | 6, (ticks >> 8) & 0xFF, ticks & 0xFF], [CMD_AUX | 7, prescale & 7]]


def cmd_event(set_=0, clear=0):
    """Set, then clear, global event flags (bit f = flag f; a set wins). Reply
    [1] is the flags before."""
    return [CMD_EVENT, set_ & 0xFF, clear & 0xFF]


def cmd_event_read():
    """Reply[1] is the eight global event flags."""
    return [CMD_EVENT, 0x00]  # sets nothing (and no clear byte): just the readback


def cmd_sync(mask):
    """Barrier mask: bit k = SM k takes part in WAIT SYNC (0: barrier off).
    Reply[1] is {released[3:0], arrived[3:0]}."""
    return [CMD_SYNC, mask & 0xF]


def cmd_chan(flush=0):
    """Flush byte channels (bit c = channel c). Reply[1] is {full[3:0], empty[3:0]}."""
    return [CMD_CHAN, flush & 0xF]


def cmd_exec_status():
    """Reply[1] is {refused[3:0], pending[3:0]} (bit k = SM k); reading clears refused."""
    return [CMD_EXEC_STATUS, 0x00]


def cmd_irq_flags(mask=1):
    """SELECT mask (send the one in use to keep it) plus one byte: reply[1] is
    the IRQ flags, block 0 in bits 3:0 and block 1 in bits 7:4."""
    return [CMD_SELECT | (mask & 15), 0x00]


def cmd_exec(instr, check=False):
    """The selected state machines run instr once, next, even while halted; the
    PC doesn't advance (a jump still jumps). Each has its own EXEC register: one
    still pending (a WAIT that hasn't released) refuses it. check: one more
    byte, whose reply ([3]) is {refused[3:0], pending[3:0]} after this EXEC."""
    return [CMD_EXEC, (instr >> 8) & 0xFF, instr & 0xFF] + ([0x00] if check else [])


def cmd_owner(sm1_pins=0, block1_pins=None):
    """Which state machine drives each physical pin: pin k is driven by SM
    {block1_pins[k], sm1_pins[k]} (so with block1_pins clear, sm1_pins picks
    SM1 over SM0). See owner_masks() to build both from a pin -> SM map."""
    if block1_pins is None:
        return [CMD_OWNER, sm1_pins & 0xFF]
    return [CMD_OWNER, sm1_pins & 0xFF, block1_pins & 0xFF]


def owner_masks(pin_sm):
    """{physical pin: state machine 0-3} -> cmd_owner() arguments."""
    lo = sum(1 << k for k, sm in pin_sm.items() if sm & 1)
    hi = sum(1 << k for k, sm in pin_sm.items() if sm & 2)
    return lo, hi


def cmd_write_imem(addr, words):
    """WRITE_IMEM from addr (0-31) in the bank of each selected state machine;
    the address wraps at 32."""
    addr &= IMEM_DEPTH - 1
    payload = [(CMD_WRITE_IMEM_HI if addr >= 16 else CMD_WRITE_IMEM) | (addr & 0xF)]
    for word in words:
        payload += [(word >> 8) & 0xFF, word & 0xFF]
    return payload


def cmd_clkdiv(divisor):
    """Run the state machine at clk / divisor (1-65536); 1 is full speed."""
    assert 1 <= divisor <= 0x10000
    n = divisor - 1
    return [CMD_CLKDIV, (n >> 8) & 0xFF, n & 0xFF]


def divisor_for(clk_hz, tick_hz):
    """Integer divisor that brings clk_hz closest to tick_hz, and the tick rate it gives."""
    d = max(1, min(0x10000, round(clk_hz / tick_hz)))
    return d, clk_hz / d


def cmd_pincfg(pin0=PAD_OD, pin1=PAD_OFF, pin2=PAD_OFF, pin3=PAD_OFF):
    return [CMD_PINCFG, pin0 | (pin1 << 2) | (pin2 << 4) | (pin3 << 6)]


def bitdiv_for(cycles_per_bit):
    """BITCLK period (quarter state machine cycles) for a bit length in cycles."""
    q = round(4 * cycles_per_bit)
    assert 4 <= q <= 0xFFFF, "bit clock period out of range"
    return q


def cmd_bitclk(cycles_per_bit, resync_pin=None):
    """Bit clock for WAIT BIT: one strobe per bit, re-aligned on every transition
    of resync_pin (a state machine pin 0-7) if given."""
    q = bitdiv_for(cycles_per_bit)
    arg = 0 if resync_pin is None else 0x8 | (resync_pin & 7)
    return [CMD_BITCLK | arg, q >> 8, q & 0xFF]


# CRC presets: (width, polynomial, start value, check value). The check value is
# what the CRC register holds after a whole frame, CRC included, has gone through
# in wire order; MOV ..., CRC_OK compares against it.
CRC_USB5 = (5, 0x05, 0x1F, 0x0C)
CRC_USB16 = (16, 0x8005, 0xFFFF, 0x800D)
CRC_CAN15 = (15, 0x4599, 0x0000, 0x0000)
CRC_ETH32 = (32, 0x04C11DB7, 0xFFFFFFFF, 0xC704DD7B)
CRC_SMBUS8 = (8, 0x07, 0x00, 0x00)


def cmd_crc(width, poly, init, check, setup_b=False):
    """Host transactions that set up the CRC unit (send each one separately).
    Values are shifted up so the CRC's top bit is bit 31. setup_b: the second
    setup (at most 16 bits wide), which SET CRC with CRC_SETUP_B restarts into."""
    assert not setup_b or width <= 16, "setup B is at most 16 bits wide"
    shift = 32 - width
    out = []
    for arg, value in enumerate((poly, init, check)):
        arg |= 4 if setup_b else 0
        v = (value << shift) & 0xFFFFFFFF
        out.append([CMD_CRC | arg, v >> 24, (v >> 16) & 0xFF, (v >> 8) & 0xFF, v & 0xFF])
    return out


def cmd_linecfg(pin=0, diff=False, nrzi=False, idle=0, stuff=0, stuff_ones=True):
    """Line coder setup: coded pin (and its complement on pin + 1 if diff), NRZI
    (a 0 is a transition), the idle line level, and bit stuffing after `stuff`
    bits (0 = off): runs of 1s (USB, HDLC) or, with stuff_ones=False, runs of
    either value (CAN)."""
    lo = (pin & 7) | (diff << 3) | (nrzi << 4) | ((idle & 1) << 5) | ((stuff > 0) << 6)
    hi = (stuff & 7) | (stuff_ones << 3)
    return [CMD_LINECFG, lo, hi]


def cmd_seed(seed):
    """Seed the random source (16 bits; 0 counts as 1). It steps once per state
    machine cycle, so the same seed and program give the same run."""
    return [CMD_AUX, (seed >> 8) & 0xFF, seed & 0xFF]


def cmd_rand_mask(mask):
    """IN RAND reads the random byte ANDed with mask: with k bits set it is 0
    with probability 2^-k (IN RAND / MOV X, ISR / JMP !X branches that often)."""
    return [CMD_AUX | 1, mask & 0xFF]


def cmd_jitter(mask):
    """Each instruction's delay grows by (random & mask) cycles, mask 0-7 (0: off)."""
    return [CMD_AUX | 2, mask & 7]


def cmd_timer(prescale=0):
    """The timer counts state machine cycles divided by 2^prescale (0-7), up to
    65535: IN TIMER reads it as 255 past 255, time16() all 16 bits."""
    return [CMD_AUX | 3, prescale & 7]


def cmd_matcher(irq=None, halt=False, event=None):
    """What a tripped rule does: set block IRQ flag irq (0-3), or global event
    flag event (0-7: any state machine, either block, can wait on it), and/or
    halt the state machine. Also clears the tripped-rule flags (cmd_match_read())."""
    assert irq is None or event is None, "one flag: a block IRQ or a global event"
    if event is not None:
        v = 4 | 16 | (event & 3) | ((event >> 2 & 1) << 5)
    else:
        v = 0 if irq is None else 4 | (irq & 3)
    return [CMD_AUX | 4, v | (8 if halt else 0)]


MATCH_ANY = 15  # rule position: any byte of the frame


def cmd_rule(r, value, mask=0xFF, pos=MATCH_ANY, chain=False, trip=False, enable=True):
    """Matcher rule r (0-3): hit a pushed byte equal to value in the mask bits, at
    position pos of the frame (MOV FRAME starts one; MATCH_ANY: any position,
    and positions stop counting at 15). chain: only after rule r-1 hit an
    earlier byte of the frame. trip: a hit trips the matcher (cmd_matcher())."""
    cfg = (pos & 15) | (chain << 4) | (trip << 5) | (enable << 7)
    return [CMD_AUX | 8 | (r & 3), value & 0xFF, mask & 0xFF, cfg]


def cmd_match_read():
    """Reply[1] is {rules tripped since cmd_matcher(), rules hit this frame}."""
    return [CMD_AUX | 5, 0x00]  # 0x75 writes nothing: just the readback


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
SET_CRC = 3              # SET destination 3: CRC control (CRC_* bits below)
SET_LINE = 5             # SET destination 5: line coder control (LINE_* bits below)
LINE_RX, LINE_TX, LINE_RESTART = 1, 2, 4
CRC_RESTART, CRC_OUT, CRC_IN, CRC_NEXT_BYTE, CRC_SETUP_B = 1, 2, 4, 8, 16
SET_FIFO = 6             # SET destination 6: FIFO transactions (FIFO_* bits below)
FIFO_RX_COMMIT, FIFO_RX_DISCARD, FIFO_TX_COMMIT, FIFO_TX_REWIND, FIFO_TX_FLUSH = 1, 2, 4, 8, 16
MOV_STATUS = 3           # MOV op 3: a status bit (STATUS_* sources below)
STATUS_IRQ0, STATUS_TX_EMPTY, STATUS_RX_FULL, STATUS_OSR_EMPTY, STATUS_ISR_EQ_OSR = 0, 4, 5, 6, 7
MOV_CRC_OK, MOV_CRC = 4, 5  # MOV sources: 1 if the CRC matches the check value; its top byte
TIMER, RAND = 4, 5       # IN sources: cycles since the last IN TIMER (and restart); random byte
FRAME = 3                # MOV destination 3: the matcher starts a new frame (source unused)


# ---------------------------------------------------------------------------
# Assembler: one function per instruction, each taking delay= and side=
# ---------------------------------------------------------------------------


def jmp(addr, cond=ALWAYS, delay=0, side=None):
    return encode(OP_JMP, cond, addr, ds(delay, side))


WAIT_GPIO, WAIT_BIT, WAIT_IRQ, WAIT_SYNC = 0, 1, 2, 3  # WAIT sources
IRQ_FLAGS = 4  # shared by both state machines of a block
EVENT_FLAGS = 8  # global: shared by all four state machines and the host


def irq(flag, clear=False, delay=0, side=None):
    """IRQ SET / IRQ CLEAR flag (0-3)."""
    return encode(OP_IRQ, (1 << 1) if clear else 0, flag & 3, ds(delay, side))


def event(flag, clear=False, delay=0, side=None):
    """Set / clear global event flag (0-7), which every state machine sees."""
    return encode(OP_IRQ, (1 << 1) if clear else 0, 16 | (flag & 7), ds(delay, side))


def wait_event(pol, flag, keep=False, delay=0, side=None):
    """WAIT 1 EV flag: stall until global event flag (0-7) is set, then clear
    it (keep=True leaves it set, so several state machines can start on one
    event). WAIT 0 EV flag: stall until it is clear."""
    return encode(OP_WAIT, ((pol & 1) << 2) | WAIT_IRQ, 16 | (8 if keep else 0) | (flag & 7),
                  ds(delay, side))


def wait_sync(delay=0, side=None):
    """WAIT SYNC: stall at the barrier until every state machine in the SYNC
    mask (cmd_sync()) is there; they all leave on the same clock edge."""
    return encode(OP_WAIT, (1 << 2) | WAIT_SYNC, 0, ds(delay, side))


def call(addr, delay=0, side=None):
    """CALL addr (in this bank): one-level subroutine call; RET returns."""
    return encode(OP_IRQ, 0b100, addr, ds(delay, side))


def ret(delay=0, side=None):
    """RET: jump back to the instruction after the last CALL (bank included)."""
    return encode(OP_IRQ, 0b110, 0, ds(delay, side))


def wait_irq(pol, flag, keep=False, delay=0, side=None):
    """WAIT 1 IRQ flag: stall until the flag is set, then clear it (unless keep).
    WAIT 0 IRQ flag: stall until it is clear."""
    return encode(OP_WAIT, ((pol & 1) << 2) | WAIT_IRQ, (8 if keep else 0) | (flag & 3),
                  ds(delay, side))


def wait_bit(realign=False, delay=0, side=None):
    """WAIT 1 BIT: stall until the next bit clock strobe (the middle of a bit).
    realign (WAIT 0 BIT): restart the bit clock so it strobes half a bit from
    now, dropping any held strobe; never stalls."""
    return encode(OP_WAIT, ((0 if realign else 1) << 2) | WAIT_BIT, 0, ds(delay, side))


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


# ALU (MOV destination 4): d = d op s. Operand pairs: (X, Y), (Y, X), (X, ISR),
# (X, OSR); INC / DEC take X, Y, ISR or OSR. Each sets the flags Z (result 0)
# and C (ADD / INC: carry out; SUB / CMP / DEC: no borrow, d >= s; logic: 0),
# which SKIP tests.
ALU_ADD, ALU_SUB, ALU_AND, ALU_OR, ALU_XOR, ALU_CMP, ALU_INC, ALU_DEC = range(8)
_ALU_PAIRS = {(X, Y): 0, (Y, X): 1, (X, ISR): 2, (X, OSR): 3}
_ALU_TARGETS = {X: 0, Y: 1, ISR: 2, OSR: 3}


def alu(op, dst=X, src=Y, delay=0, side=None):
    if op in (ALU_INC, ALU_DEC):
        form = _ALU_TARGETS[dst]
    else:
        assert (dst, src) in _ALU_PAIRS, "ALU operands: X,Y  Y,X  X,ISR  X,OSR"
        form = _ALU_PAIRS[(dst, src)]
    return encode(OP_MOV, 4, (op << 2) | form, ds(delay, side))


def add(dst=X, src=Y, **kw): return alu(ALU_ADD, dst, src, **kw)
def sub(dst=X, src=Y, **kw): return alu(ALU_SUB, dst, src, **kw)
def and_(dst=X, src=Y, **kw): return alu(ALU_AND, dst, src, **kw)
def or_(dst=X, src=Y, **kw): return alu(ALU_OR, dst, src, **kw)
def xor(dst=X, src=Y, **kw): return alu(ALU_XOR, dst, src, **kw)
def cmp(dst=X, src=Y, **kw): return alu(ALU_CMP, dst, src, **kw)
def inc(reg=X, **kw): return alu(ALU_INC, reg, **kw)
def dec(reg=X, **kw): return alu(ALU_DEC, reg, **kw)


# SKIP cond: skip the next instruction if the flags say so (after CMP d, s:
# EQ d == s, NE, GE d >= s, LT d < s, GT d > s, LE d <= s; unsigned)
SKIP_Z, SKIP_NZ, SKIP_C, SKIP_NC, SKIP_GT, SKIP_LE, SKIP_ALWAYS, SKIP_NEVER = range(8)
SKIP_EQ, SKIP_NE, SKIP_GE, SKIP_LT = SKIP_Z, SKIP_NZ, SKIP_C, SKIP_NC


SKIP_T, SKIP_NT = 8, 9  # the timeout ran out (T) / didn't (see tmo())


def skip(cond, delay=0, side=None):
    return encode(OP_IRQ, 0b111, cond & 0xF if cond >= 8 else cond & 7, ds(delay, side))


# Extension instructions: PUSH / PULL encoding with bit 4 set; [7:5] the
# operation, [3:0] its argument. RP2040's PUSH / PULL leave bits 4:0 at 0.
EXT_EDGE, EXT_ANY, EXT_TMO, EXT_TIME, EXT_MATCH, EXT_LOAD, EXT_STORE, EXT_PEEK = range(8)
ANY_EVENTS, ANY_PINS_HIGH, ANY_PINS_LOW, ANY_IRQS = range(4)  # wait_any() sources


def ext(op, arg=0, delay=0, side=None):
    return encode(OP_PUSH, op, 16 | (arg & 15), ds(delay, side))


def wait_edge(rising, pin, delay=0, side=None):
    """WAIT EDGE: stall until pin goes high (rising) or low, having been the
    other way the cycle before: an edge, not a level."""
    return ext(EXT_EDGE, (8 if rising else 0) | (pin & 7), delay, side)


def wait_any(src, clear=False, delay=0, side=None):
    """WAIT ANY: stall until any bit of the mask in X is set in src (ANY_EVENTS:
    the global event flags; ANY_PINS_HIGH / ANY_PINS_LOW: the pins; ANY_IRQS:
    the block's IRQ flags); then X = those bits. clear: also clear the event /
    IRQ flags that fired. A timeout leaves X = 0."""
    return ext(EXT_ANY, (4 if clear else 0) | (src & 3), delay, side)


def tmo(arm=True, delay=0, side=None):
    """TMO 1 starts the timeout (cmd_timeout()); when it runs out, T is set and
    any WAIT, blocking PUSH / PULL, WAIT EDGE / ANY or PEEK goes on without its
    effect instead of stalling. SKIP T / NT test it. TMO 0 stops it; both clear T."""
    return ext(EXT_TMO, 1 if arm else 0, delay, side)


def time16(delay=0, side=None):
    """{Y, X} = the timer, 16 bits, which restarts (like IN TIMER)."""
    return ext(EXT_TIME, 0, delay, side)


def match(clear=False, delay=0, side=None):
    """Run the matcher on ISR without pushing it: Z = a rule hit, C = one
    tripped (SKIP tests them). clear: then empty ISR."""
    return ext(EXT_MATCH, 1 if clear else 0, delay, side)


def mem_load(dest=OSR, inc=False, delay=0, side=None):
    """LOAD: OSR (or ISR, full) = data memory byte {Y[2:0], X}; inc: then {Y, X} += 1.
    Takes 3 cycles when the memory is free."""
    assert dest in (OSR, ISR)
    return ext(EXT_LOAD, (2 if dest == ISR else 0) | (1 if inc else 0), delay, side)


def mem_store(src=ISR, inc=False, delay=0, side=None):
    """STORE: data memory byte {Y[2:0], X} = ISR (or OSR); inc: then {Y, X} += 1."""
    assert src in (OSR, ISR)
    return ext(EXT_STORE, (2 if src == OSR else 0) | (1 if inc else 0), delay, side)


def peek(dest=X, block=True, delay=0, side=None):
    """dest (X, Y, ISR or OSR) = the byte the next PULL would take, which
    stays. block=False: if there is none, go on and leave dest alone."""
    return ext(EXT_PEEK, {X: 0, Y: 1, ISR: 2, OSR: 3}[dest] | (0 if block else 4), delay, side)


def set_osr(value, side=None):
    """SET OSR, imm8 (OSR full): the delay field carries the top 3 bits, so no delay."""
    field = (value >> 5) & 7
    if side is not None:
        field |= 0x10 | ((side & 1) << 3)
    return encode(OP_SET, 7, value & 0x1F, field)


def status(dest, src, delay=0, side=None):
    """MOV dest, STATUS src: 1 if the condition holds, else 0 (IRQ flag src for 0-3)."""
    return encode(OP_MOV, dest, (MOV_STATUS << 3) | (src & 7), ds(delay, side))


def padded(program):
    """Fill the rest of IMEM with JMP-to-self so stale words can never run."""
    assert len(program) <= IMEM_DEPTH, f"program is {len(program)} words, IMEM holds {IMEM_DEPTH}"
    return program + [jmp(i) for i in range(len(program), IMEM_DEPTH)]


IMEM_BANKS = 8  # 256 words: eight banks of 32


def far_code(bank, pc):
    """SET X value for a far jump with MOV PC, ::X to word pc (0, 8, 16 or 24) of bank."""
    assert pc % 8 == 0, "MOV PC, ::X reaches words 0, 8, 16 and 24 of a bank"
    addr = (bank << 5) | pc  # bits 7:3 come from X bits 0:4
    return sum(((addr >> (7 - i)) & 1) << i for i in range(5))


class Asm:
    """A program that spans banks. Words are placed with org(bank, pc); labels
    are names; JMP / CALL targets must be in the same bank (the hardware's
    5-bit address), and far(label) jumps anywhere (word 0, 8, 16 or 24)."""

    def __init__(self):
        self.items = {}   # address (bank * 32 + pc) -> int or callable(asm) -> int
        self.labels = {}
        self.here = 0
        self.bank = 0

    def org(self, bank, pc=0):
        self.bank, self.here = bank, bank * IMEM_DEPTH + pc

    def label(self, name):
        assert name not in self.labels, name
        self.labels[name] = self.here

    def put(self, item):
        assert self.here // IMEM_DEPTH == self.bank, "code runs off the end of bank %d" % self.bank
        assert self.here not in self.items, "word %d used twice" % self.here
        self.items[self.here] = item
        self.here += 1

    def local(self, name, at):
        if isinstance(name, int):  # a word number in this bank
            return name
        addr = self.labels[name]
        assert addr // IMEM_DEPTH == at // IMEM_DEPTH, \
            "%s is in bank %d, not %d: use far()" % (name, addr // IMEM_DEPTH, at // IMEM_DEPTH)
        return addr % IMEM_DEPTH

    # instructions with label targets
    def jmp(self, target, cond=ALWAYS, **kw):
        here = self.here
        self.put(lambda a: jmp(a.local(target, here), cond, **kw))

    def call(self, target, **kw):
        here = self.here
        self.put(lambda a: call(a.local(target, here), **kw))

    def far(self, target):
        """SET X, ...; MOV PC, ::X: a jump to any bank (X is overwritten)."""
        self.put(lambda a: set_(X, far_code(a.labels[target] // IMEM_DEPTH, a.labels[target] % IMEM_DEPTH)))
        self.put(mov(PC, X, MOV_BITREV))

    def __call__(self, *words):
        for w in words:
            self.put(w)

    def assemble(self):
        """{bank: [32 words]} for the banks used; unused words are JMP-to-self."""
        out = {}
        for addr, item in self.items.items():
            bank = addr // IMEM_DEPTH
            words = out.setdefault(bank, [jmp(i) for i in range(IMEM_DEPTH)])
            words[addr % IMEM_DEPTH] = item(self) if callable(item) else item
        return out

    def used(self):
        return {b: sum(1 for a in self.items if a // IMEM_DEPTH == b) for b in range(IMEM_BANKS)}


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


# ---------------------------------------------------------------------------
# Bit clock programs: the bit rate is set by BITCLK, not by instruction timing,
# so any rate (fractions of a cycle included) runs with the same program
# ---------------------------------------------------------------------------

# 8N1 receiver on ui[0]. Configure with cmd_bitclk(cycles_per_bit, resync_pin=0):
# the bit clock re-aligns on every edge, so the sender's clock may be several
# percent off.
# While idle it re-aligns (dropping held strobes) every other cycle, so the
# start bit's own edge re-alignment is the last one: re-aligning again after
# seeing the edge would put every sample one cycle later.
UART_RX_BITCLK = [
    wait_bit(realign=True),     # 0: idle: drop held strobes
    jmp(0, PIN0),               # 1: line still high: keep waiting for the start bit
    wait_bit(),                 # 2: middle of the start bit
    set_(X, 7),                 # 3
    wait_bit(),                 # 4: middle of a data bit
    in_(PINS, 1),               # 5: (IN shifts left, so the byte arrives reversed)
    jmp(4, X_DEC),              # 6
    mov(ISR, ISR, MOV_BITREV),  # 7: LSB first -> normal bit order
    push(blk=0),                # 8
    wait_bit(),                 # 9: middle of the stop bit
    wait(1, 0),                 # 10: line back at mark (a stop bit held low is not a start)
    jmp(0),                     # 11
]

# ---------------------------------------------------------------------------
# UART frame formats other than 8N1: 5-9 data bits, parity N/E/O/M/S, 1, 1.5
# or 2 stop bits ("7N2", "9N1", "8E1", "5O1.5"), 1 bit = 10 clk. The host does
# the parity: the chip moves bits, and parity is a property of the data.
# ---------------------------------------------------------------------------


def uart_format(fmt):
    """"7N2" -> (data bits, parity letter, stop bits)."""
    fmt = fmt.upper()
    data, parity, stop = int(fmt[0]), fmt[1], float(fmt[2:])
    assert 5 <= data <= 9, "5 to 9 data bits"
    assert parity in "NEOMS", "parity N, E, O, M(ark) or S(pace)"
    assert stop in (1, 1.5, 2), "1, 1.5 or 2 stop bits (0 leaves no idle level to find the next start bit)"
    return data, parity, stop


def _uart_nbits(fmt):
    data, parity, _ = uart_format(fmt)
    return data + (parity != "N")  # bits after the start bit, before the stop bit


def _uart_parity(value, data, parity):
    ones = bin(value & ((1 << data) - 1)).count("1")
    return {"E": ones & 1, "O": 1 - (ones & 1), "M": 1, "S": 0}[parity]


def _delay_words(cycles, first, last_jmp):
    """Words lasting `cycles` cycles in all (2-24): first(delay), any NOPs,
    then last_jmp(delay); each word lasts 1-8 cycles."""
    chunks, left = [], cycles
    while left > 0:
        chunks.append(min(8, left))
        left -= chunks[-1]
    if len(chunks) == 1:  # first and last_jmp both needed
        chunks = [chunks[0] - 1, 1]
    words = [first(chunks[0] - 1)]
    words += [mov(NULL, NULL, delay=c - 1) for c in chunks[1:-1]]
    return words + [last_jmp(chunks[-1] - 1)]


def uart_tx_program(fmt="8N1"):
    """Transmitter for any frame format, on uo[0]. Host: write uart_tx_bytes().
    Formats with more than 8 bits after the start bit (9 data bits, or 8 plus
    parity) take two FIFO bytes per character; keep the FIFO fed (the second
    is pulled mid-character)."""
    n = _uart_nbits(fmt)
    stop_cycles = round(uart_format(fmt)[2] * BIT_CYCLES)
    prog = [
        set_(PINS, 1),               # 0: idle high
        pull(),                      # 1: next character (bits 0-7)
        set_(PINS, 0, delay=7),      # 2: start bit: 8 cycles here + 2 below
        set_(Y, n - 1),              # 3
        pull(ife=1),                 # 4: bits 8-9 of a long character (1 cycle,
        out(PINS, 1, delay=7),       # 5:   counted in the bit before): data or
        jmp(4, Y_DEC),               # 6:   parity bit, LSB first, 10 cycles each
        mov(NULL, NULL),             # 7: the last bit's 10th cycle (no PULL IfE)
    ]
    # stop: SET PINS 1, NOPs, JMP 1, then PULL's cycle: stop_cycles in all
    prog += _delay_words(stop_cycles - 1, lambda d: set_(PINS, 1, delay=d), lambda d: jmp(1, delay=d))
    return prog


def uart_rx_program(fmt="8N1"):
    """Receiver for any frame format, on ui[0]. Samples each bit in its middle,
    including the first stop bit, so the host can check parity and framing.
    Pushes ceil((n + 1) / 8) bytes per character, n = data + parity bits
    (decode with uart_rx_decode()); back-to-back characters are fine."""
    n = _uart_nbits(fmt)
    return [
        wait(0, 0),                  # 0: start bit
        set_(Y, n - 1, delay=7),     # 1
        mov(ISR, NULL, delay=2),     # 2: middle of bit 0 is 12 cycles after WAIT completes
        in_(PINS, 1, delay=7),       # 3: sample (first bit ends up highest)
        push(iff=1, blk=0),          # 4: every 8 bits -> RX FIFO
        jmp(3, Y_DEC),               # 5: 10 cycles per bit
        in_(PINS, 1),                # 6: the middle of the stop bit
        push(blk=0),                 # 7: the rest (1-8 bits; count back to 0)
        wait(1, 0),                  # 8: a 0 stop bit (break, framing error): wait for idle
        jmp(0),                      # 9
    ]


def uart_tx_bytes(chars, fmt="8N1"):
    """TX FIFO bytes for uart_tx_program(fmt): each character's data bits and
    parity bit, LSB first, in one byte, or two when there are more than 8."""
    data, parity, _ = uart_format(fmt)
    out_ = []
    for c in chars:
        v = c & ((1 << data) - 1)
        if parity != "N":
            v |= _uart_parity(c, data, parity) << data
        out_.append(v & 0xFF)
        if data + (parity != "N") > 8:
            out_.append(v >> 8)
    return out_


def uart_rx_count(nchars, fmt="8N1"):
    """RX FIFO bytes uart_rx_program(fmt) pushes for nchars characters."""
    return nchars * ((_uart_nbits(fmt) + 1 + 7) // 8)


def uart_rx_decode(rx_bytes, fmt="8N1"):
    """[(value, parity_ok, stop_ok)] from uart_rx_program(fmt)'s RX bytes."""
    data, parity, _ = uart_format(fmt)
    m = _uart_nbits(fmt) + 1  # bits sampled per character
    per = (m + 7) // 8
    assert len(rx_bytes) % per == 0, "a whole number of characters"
    chars = []
    for i in range(0, len(rx_bytes), per):
        bits = []
        chunk = rx_bytes[i:i + per]
        for k, byte in enumerate(chunk):
            nb = 8 if k < per - 1 else m - 8 * (per - 1)
            bits += [(byte >> j) & 1 for j in range(nb - 1, -1, -1)]  # first sampled is highest
        value = sum(b << j for j, b in enumerate(bits[:data]))
        par_ok = parity == "N" or bits[data] == _uart_parity(value, data, parity)
        chars.append((value, par_ok, bits[-1] == 1))
    return chars


# ---------------------------------------------------------------------------
# Driver helpers. A driver operation is a generator that yields SPI
# transactions (byte lists) and is sent each reply, so one driver runs from
# cocotb (arun), the JTAG rig or an ESP32 (run).
# ---------------------------------------------------------------------------


def run(gen, xfer):
    """Drive a generator with a blocking xfer(bytes) -> reply bytes."""
    try:
        tx = next(gen)
        while True:
            tx = gen.send(xfer(tx))
    except StopIteration as e:
        return e.value


async def arun(gen, xfer):
    """The same with an async xfer (cocotb)."""
    try:
        tx = next(gen)
        while True:
            tx = gen.send(await xfer(tx))
    except StopIteration as e:
        return e.value


def fifo_stream(tx=(), n_rx=0, polls=5000):
    """Feed the selected state machine's TX FIFO and drain its RX FIFO until
    all of tx is written and n_rx bytes are read. Writes only while there is
    room and reads only while there is data, so nothing is lost."""
    tx, rx = list(tx), []
    for _ in range(polls):
        if not tx and len(rx) >= n_rx:
            return rx
        st = (yield cmd_status())[0]
        if st & (ST_TX_OVF | ST_RX_UDF):
            raise RuntimeError("FIFO error, status 0x%02x" % st)
        if tx and not st & ST_TX_FULL:
            k = min(len(tx), FIFO_DEPTH if st & ST_TX_EMPTY else 1)
            yield cmd_write_tx(tx[:k])
            tx = tx[k:]
        if len(rx) < n_rx and not st & ST_RX_EMPTY:
            rx += (yield cmd_read_rx(1))[1:]
    raise TimeoutError("%d TX bytes unsent, %d/%d RX bytes read" % (len(tx), len(rx), n_rx))


def fifo_preload(frame):
    """Halt, fill the TX FIFO, resume: the program starts with the whole frame
    queued, so its timing doesn't depend on the host. Returns what didn't fit."""
    yield cmd_ctrl(0)
    yield cmd_write_tx(frame[:FIFO_DEPTH])
    yield cmd_ctrl(CTRL_RUN)
    return list(frame[FIFO_DEPTH:])


def read_all(limit=64):
    """Whatever the selected state machine's RX FIFO holds (up to limit bytes)."""
    out_ = []
    for _ in range(limit):
        if (yield cmd_status())[0] & ST_RX_EMPTY:
            break
        out_ += (yield cmd_read_rx(1))[1:]
    return out_


def load(program, sm=SM0, base=0, txn=False, run_=True):
    """Halt, reset and flush state machine sm, write its program (a word list
    for its home bank, or an Asm spanning banks of its block), set its pin
    base and start it from its home bank's word 0 (unless run_ is False)."""
    yield cmd_select(sm)
    yield cmd_ctrl(CTRL_SM_RST | CTRL_FIFO_CLR)
    home = 0 if sm in (SM0, SM2) else 1
    banks = program.assemble() if isinstance(program, Asm) else {home: padded(program)}
    for b in sorted(banks):
        yield cmd_smcfg(base=base, bank=b, txn=txn)
        yield cmd_write_imem(0, banks[b])
    yield cmd_smcfg(base=base, bank=home if home in banks else min(banks), txn=txn)
    yield cmd_ctrl(CTRL_SM_RST | (CTRL_RUN if run_ else 0))


def exec_(*instrs):
    """EXEC each instruction on the selected state machine(s), in order."""
    for i in instrs:
        yield cmd_exec(i)


def rev8(v):
    """Bit-reverse a byte (IN shifts left, so the first bit in lands in bit 7)."""
    return int("{:08b}".format(v & 0xFF)[::-1], 2)


def bits_lsb(data, n=None):
    """Bytes -> bits, LSB of each byte first (n: keep only the first n)."""
    bits = [(b >> i) & 1 for b in data for i in range(8)]
    return bits if n is None else bits[:n]


def pack_lsb(bits):
    """Bits -> bytes, first bit in bit 0 (OUT shifts right)."""
    return [sum(b << i for i, b in enumerate(bits[k:k + 8])) for k in range(0, len(bits), 8)]


def unpack_in(rx_bytes, nbits):
    """Bits sampled by a program that pushes every 8 IN PINS, 1 and then
    flushes the rest: full bytes have the first bit in bit 7, the last byte
    holds the remaining 1-8 bits in its low bits."""
    full = (nbits - 1) // 8
    bits = []
    for b in rx_bytes[:full]:
        bits += [(b >> i) & 1 for i in range(7, -1, -1)]
    rest = nbits - 8 * full
    last = rx_bytes[full]
    return bits + [(last >> i) & 1 for i in range(rest - 1, -1, -1)]


PROGRAMS = {
    "uart_tx": UART_TX,
    "uart_rx": UART_RX,
    "spi_controller": SPI_CONTROLLER,
    "spi_target": SPI_TARGET,
    "i2c_controller": I2C_CONTROLLER,
    "i2c_target": I2C_TARGET,
    "uart_rx_bitclk": UART_RX_BITCLK,
}

for _name, _program in PROGRAMS.items():
    assert len(_program) <= IMEM_DEPTH, f"{_name} is {len(_program)} words"
