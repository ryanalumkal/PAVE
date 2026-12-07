<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

This project is four small programmable I/O state machines inspired by the RP2040 PIO block. A host loads
short programs into them over SPI, and the programs then drive the GPIO pins to emulate serial protocols.
Ready-made programs for UART, SPI (controller and target), I2C (controller and target), low-speed USB (host
and device) and CAN are described below. The state machines can run up to four protocols at once, or pair up
on one, such as a receiver and a transmitter on the same bus (see Four state machines in two blocks).

The state machines come in two blocks of two, like RP2040's two PIO blocks. Each block has a 256-word × 16-bit
instruction memory in eight banks of 32 words: one IHP dual-port SRAM macro (`RM_IHPSG13_2P_256x16`), one port
per state machine (see Instruction memory). A state machine starts in its home bank and can far jump into the
others in its block, so one program can be up to 256 words, and the two blocks can hold two such programs (USB
and CAN, for example) at once. The programs survive `rst_n`. Each state machine has:

- 8-bit `X` and `Y` scratch registers.
- An 8-bit input shift register (ISR) and output shift register (OSR).
- A 16-entry TX FIFO (host → state machine, read with `PULL`) and a 16-entry RX FIFO (state machine → host, written with `PUSH`).
- A small ALU with zero and carry flags (see ALU and SKIP).

All four share an event bus: eight global event flags, a barrier, and four byte channels that carry bytes from
one state machine to another without the host (see Event bus). They also share a 2 KB data memory, a third
IHP SRAM macro, which holds packet buffers that `PUSH` and `PULL` fill and play out, and which `LOAD` and
`STORE` reach directly (see Data memory).

Instructions are 16 bits wide: `[15:13]` opcode, `[12:8]` delay/side-set, `[7:0]` arguments.

| Opcode | Instruction | Summary |
|--------|-------------|---------|
| `000`  | `JMP`       | Jump (within the bank) always, or on `!X`, `X--`, `!Y`, `Y--`, `X != Y`, `PIN0` (pin 0 high), `PIN1` (pin 1 high). While the line coder receives, `PIN0`/`PIN1` see what `IN PINS` sees |
| `001`  | `WAIT`      | Source `00` (GPIO): stall until pin `index` matches the polarity. Source `01` (BIT): wait for the bit clock, see Bit clock. Source `10` (IRQ): stall until IRQ flag `index[1:0]`, or global event flag `index[2:0]` with `index[4]` set, matches the polarity (`index[3]`: `WAIT 1` leaves it set). Source `11` (SYNC): the barrier, see Event bus |
| `010`  | `IN`        | Shift 1–8 bits from pins / X / Y / NULL / `TIMER` / `RAND` / ISR / OSR into the ISR |
| `011`  | `OUT`       | Shift 1–8 bits out of the OSR to pins / X / Y / NULL / PINDIRS / PC / ISR. `OUT PC` with 6 or more bits is a far jump |
| `100`  | `PUSH`/`PULL` | Move the ISR into the RX FIFO, or the TX FIFO into the OSR (with IfFull/IfEmpty and Block flags). With bit 4 set: the extension instructions (`WAIT EDGE`, `WAIT ANY`, `TMO`, `TIME16`, `MATCH`, `LOAD`, `STORE`, `PEEK`), see Extension instructions |
| `101`  | `MOV`       | Copy a source (pins / X / Y / NULL / `CRC_OK` / `CRC` / ISR / OSR) to a destination, optionally inverted or bit-reversed, or read a status bit. `MOV PC` is a far jump. `MOV FRAME` starts a new frame for the matcher. Destination 4 is the ALU (`ADD` `SUB` `AND` `OR` `XOR` `CMP` `INC` `DEC`) |
| `110`  | `IRQ`       | Set IRQ flag `index[1:0]` (global event flag `index[2:0]` with `index[4]` set), or clear it when bit 6 is set. With bit 7 set: `CALL` / `RET` / `SKIP` |
| `111`  | `SET`       | Write a 5-bit immediate to pins / X / Y / PINDIRS, control the CRC unit (`SET CRC`), the line coder (`SET LINE`) or the FIFOs (`SET FIFO`), or load OSR with an 8-bit constant |

See Program flow, constants and status, ALU and SKIP, and Extension instructions for the instructions that
go beyond RP2040's.

### Delay and side-set

Bits `[12:8]` of every instruction are `{side_en, side_val, delay[2:0]}`:

- `delay` (0–7) adds that many idle cycles after the instruction completes. A stalled instruction (a `WAIT` that
  isn't satisfied, or a blocking `PUSH`/`PULL` on a full or empty FIFO) only starts its delay once it completes.
- When `side_en` is set, `side_val` drives the side-set pin on the same cycle as the instruction. That's pin 1
  (`uo_out[1]`) after reset, typically SCL or SCK; PINCTL (`cmd_pinctl(side_pin=n)`) moves it to any state
  machine pin. Side-set still applies while the instruction is stalled, and it wins over the instruction's own
  write to that pin.

This is how the protocol programs keep their bit timing in so few words. For example,
`OUT PINS, 1 side 0 [4]` puts a data bit out with the clock low and holds it for 5 cycles.

### Program flow, constants and status

These additions let one program make decisions fast enough for a protocol like USB, which has to reply within
a few microseconds. They have no RP2040 equivalent unless noted.

- **Far jumps.** `JMP` addresses are 5 bits, so they stay in the current bank. `MOV PC, src` jumps to
  `{bank, pc} = src[7:0]`, and `OUT PC, n` with `n` ≥ 6 does the same from the OSR, so a program can use all
  eight banks. `MOV PC, ::X` after `SET X, v` reaches word 0, 8, 16 or 24 of any bank without touching OSR
  (`pioemu.Asm.far()` does this). `MOV PC, NULL` goes to word 0 of bank 0.
- **Subroutines.** `CALL addr` (`IRQ` with bit 7 set, bit 6 clear) saves the address of the next instruction,
  bank included, and jumps to `addr` in the current bank. `RET` (bits 7 and 6 set, bit 5 clear) jumps back.
  There is one link register, so subroutines can't call others.
- **8-bit constants.** `SET OSR, imm8` (SET destination 7) loads OSR with all 8 bits: the delay field holds the
  top 3, so it has no delay. `MOV OSR, src` also leaves OSR full, so the next `PULL IfE` doesn't refill it.
- **Status bits.** `MOV dst, ?src` (MOV op `11`) writes 0 or 1. Sources: 0-3 the IRQ flags, 4 TX FIFO empty, 5 RX
  FIFO full, 6 OSR empty, 7 ISR equal to OSR. A program can then branch with `JMP !X`. This is like RP2040's
  `MOV STATUS`, with more sources.
- **FIFO transactions.** With SMCFG's transaction bit set, the FIFOs hold whole frames:

  | `SET FIFO, v` (SET destination 6) | Effect |
  |---|---|
  | `v[0]` RX commit | The bytes pushed since the last commit become visible to the host |
  | `v[1]` RX discard | Drop the bytes pushed since the last commit (a frame with a bad CRC, or not for us) |
  | `v[2]` TX commit | Free the bytes pulled since the last commit |
  | `v[3]` TX rewind | Pull the bytes since the last commit again (resend a frame that wasn't acknowledged) |
  | `v[4]` TX flush | Drop everything queued, with transactions on or off |

  Uncommitted RX bytes are hidden from READ_RX and STATUS. TX bytes pulled but not committed still take up
  room, so the host can't overwrite them, and STATUS shows `TX_EMPTY` only once nothing is unread or held.
- **EXEC.** The host's EXEC command runs one instruction on a state machine, next, even while it is halted,
  without advancing its PC. The host uses it to set registers and IRQ flags, or to start a program at any
  address. RP2040 has the same feature (`SMx_INSTR`). Each state machine has its own EXEC register with a valid
  bit, set until the instruction completes (an EXEC'd `WAIT` keeps it until it releases). An EXEC that arrives
  while one is still pending is refused, not overwritten, and recorded. Every EXEC data byte returns
  `{refused[3:0], pending[3:0]}` for all four state machines, so `cmd_exec(instr, check=True)` (one more byte)
  reads back whether it was taken. EXEC_STATUS (`0xF1`, `cmd_exec_status()`) reads the same and clears the
  refused flags.

### ALU and SKIP

`MOV` destination 4 is an 8-bit ALU (`pioemu.add()`, `sub()`, ... build it). Bits `[4:2]` are the operation,
`[1:0]` the operands:

| `[4:2]` | Operation | | `[1:0]` | Binary operands | `INC` / `DEC` |
|---|---|---|---|---|---|
| 0 | `ADD` d = d + s | | 0 | X = X op Y | X |
| 1 | `SUB` d = d - s | | 1 | Y = Y op X | Y |
| 2 | `AND` | | 2 | X = X op ISR | ISR |
| 3 | `OR` | | 3 | X = X op OSR | OSR |
| 4 | `XOR` | | | | |
| 5 | `CMP`: `SUB` that only sets the flags | | | | |
| 6 | `INC` d = d + 1 | | | | |
| 7 | `DEC` d = d - 1 | | | | |

Every ALU operation sets two flags: Z (the result is 0) and C (`ADD`/`INC`: carry out; `SUB`/`CMP`/`DEC`: no
borrow, that is d ≥ s; logic operations: 0). A CTRL state machine reset clears them. `INC`/`DEC` of ISR or OSR
leave the shift counts alone. `SKIP cond` (`IRQ` with bits 7:5 = `111`, `pioemu.skip()`) skips the next
instruction if `cond[2:0]` holds: 0 Z (equal), 1 !Z, 2 C (≥), 3 !C (<), 4 C and !Z (>), 5 !C or Z (≤), 6 always,
7 never. So `CMP X, Y` / `SKIP GE` / `JMP less` is an unsigned compare-and-branch in three words:

```
set y, 12
loop:
inc x
cmp x, y         ; X - Y
skip eq          ; Z: done
jmp loop
```

The instructions fit the existing 16-bit encoding (MOV destination 4 and RET's unused bits were free), so every
program written before still runs. A 16-bit data path was considered and left out. It would widen X, Y, ISR,
OSR, the shifters and both FIFOs: about 19,000 µm² more per state machine (76,000 for the chip), 15,600 of it
the FIFOs alone, for little a protocol program needs. 16-bit counts can be kept in two 8-bit registers
(`INC X`, `SKIP NZ`, `INC Y`).

### Bit clock

The bit clock lets a program run at any bit rate, including fractions of a cycle, and follow a sender whose
clock is a few percent off. RP2040 PIO has no equivalent; there the bit rate comes from the instruction timing
and the clock divider.

- **Period.** The bit clock strobes once per bit: every `BITDIV / 4` state machine cycles. The host sets
  `BITDIV` with BITCLK, in quarter cycles. 150, for example, is 37.5 cycles per bit.
- **Clock recovery.** With resync on, every transition of the chosen pin restarts the period half-way, so the
  next strobe falls in the middle of the bit that just started.
- **`WAIT 1 BIT`** stalls until a strobe, then continues. A strobe is held until a `WAIT 1 BIT` uses it, so a
  loop that is busy when the strobe comes doesn't miss it.
- **`WAIT 0 BIT`** restarts the period half-way and drops any held strobe. It never stalls. Use it at the start of
  a frame, such as straight after a start-bit edge, so the first strobe falls in the middle of the first bit.

The bit clock counts state machine cycles, so CLKDIV slows it too, and a CTRL step advances it by one cycle. A
CTRL state machine reset restarts it. `UART_RX_BITCLK` below is an 8N1 receiver built on it.

### CRC unit

The CRC unit checks or generates a frame's CRC as its bits go by, which a 32-word program has no room or time
to do itself. Any CRC up to 32 bits works:

| Preset in `pioemu.py` | CRC |
|---|---|
| `CRC_USB5` | USB token CRC5 |
| `CRC_USB16` | USB data CRC16 |
| `CRC_CAN15` | CAN CRC15 |
| `CRC_ETH32` | Ethernet CRC32 |
| `CRC_SMBUS8` | SMBus PEC (CRC8) |

The host sets the polynomial, start value and check value with the CRC command (`cmd_crc()`), and the program
does the rest. The two state machines of a block share these setups, though each has its own CRC register. A
CRC command sets up the block of every selected state machine. The setups have no reset, so write them before
a program uses the CRC unit. To run two protocols that need different CRCs at the same time, put them in different
blocks:

- **Feeding.** While enabled, every bit an `OUT PINS` shifts out goes into the CRC, LSB first (wire order). So
  does every bit an `IN PINS` shifts in, in arrival order. The datapath is serial, one bit per clock, which
  saves about 8,500 µm² per state machine over an 8-bit-wide one: the first bit of a feed goes in at once, so
  1-bit `OUT`/`IN PINS` (what the protocol programs use) see no difference. The rest of a wider feed goes in
  over the following clocks; an instruction that uses the CRC meanwhile (another feed, `SET CRC`, `MOV` from
  `CRC` or `CRC_OK`) waits for it, one cycle per bit still queued. An 8-bit `OUT PINS` followed at once by
  `MOV X, CRC` takes 7 cycles more than it would with a parallel datapath (the `CRC_PARALLEL` build option).
- **`SET CRC, v`** (SET destination 3):

  | Bit | Effect |
  |---|---|
  | `v[0]` | Restart from the start value |
  | `v[1]` | Take `OUT PINS` bits |
  | `v[2]` | Take `IN PINS` bits |
  | `v[3]` | Shift the CRC up a byte, to read out the next one |

  Every `SET CRC` sets both feed bits, so `SET CRC, 0` stops feeding.
- **`MOV dst, CRC_OK`** (source 4) gives 1 if the CRC equals the check value and 0 otherwise. After a whole frame
  including its CRC, that means the frame is good, so a program can branch on it straight away
  (`MOV X, CRC_OK` then `JMP !X`).
- **`MOV dst, CRC`** (source 5) gives the CRC's top byte, for a program that sends its own CRC.

The register is MSB-aligned to 32 bits, which is why one unit handles every width: `cmd_crc()` shifts the
values up for you. Always send all 4 bytes of each value.

Each block has a second setup, B, up to 16 bits wide (CRC command `0xA4`-`0xA6`; `cmd_crc(...,
setup_b=True)`). `SET CRC` with bit 4 set restarts the CRC with setup B instead. USB needs both: CRC5 on tokens
and CRC16 on data.

### Line coder

Many protocols don't put their data bits on the wire as they are. USB and HDLC use NRZI and insert a 0 after a
run of 1s. CAN inserts the opposite bit after a run of 5 equal bits. Doing that in software takes more words
and cycles than the bit itself, so the line coder does it between the program and one pin. It works on bit
clock strobes, so set up the bit clock first.

The host sets it with LINECFG (`0xB0`, then 2 bytes; `cmd_linecfg()` builds them). Only `rst_n` resets it.

| Bits | Field | Meaning |
|---|---|---|
| `[2:0]` | pin | The coded state machine pin |
| `[3]` | diff | Pin + 1 carries the complement (USB D+/D-) |
| `[4]` | NRZI | A 0 is a transition and a 1 is no change |
| `[5]` | idle | The line level before the first bit, for NRZI |
| `[6]` | stuff | Bit stuffing on |
| `[10:8]` | N | Stuff after a run of N bits (1–7) |
| `[11]` | ones | Runs of 1s only, stuffing a 0 (USB, HDLC); otherwise runs of either value, stuffing the opposite bit (CAN) |

The program switches it on and off with **`SET LINE, v`** (SET destination 5):

| Bit | Effect |
|---|---|
| `v[0]` | Receive |
| `v[1]` | Transmit |
| `v[2]` | Restart: line level back to idle, runs to 0, stuffing error cleared |

Every `SET LINE` sets both enable bits, so `SET LINE, 0` switches the coder off.

- **Receiving.** At each strobe the coder samples the pin, decodes NRZI and drops stuffed bits. `IN PINS` then
  reads the decoded bit in place of the coded pin. A stuffed bit takes a strobe of its own that the program
  never sees, so the next `WAIT 1 BIT` simply lasts one bit longer. A stuffed bit of the wrong value sets a
  stuffing error, which makes `CRC_OK` read 0 until the next restart.
- **Transmitting.** `OUT PINS` puts `OSR[0]` on the coded pin, NRZI-encoded, and its complement on pin + 1 with
  diff. It changes no other pin, so use `OUT PINS, 1`. After N bits in a run, the next strobe sends the stuffed
  bit by itself, even in the middle of a `WAIT` or a delay. A program that sends one bit per `WAIT 1 BIT` keeps
  the right timing without knowing about the stuffed bit.
- While transmitting, the bit clock doesn't re-align on edges, so the chip's own transitions don't move it.
- `SET LINE` with the restart bit also re-aligns the bit clock to that moment, like `WAIT 0 BIT`.
- While receiving a differential line, `IN PINS` and `JMP PIN` read the complement pin as 1 while both pins
  are equal, so a program sees USB's end of packet (SE0) with `JMP PIN1`.
- With the CRC unit feeding, it takes the data bits only, not the stuffed bits.

For low-speed USB with D+ on pin 0 and D- on pin 1 (J is D+ low): `cmd_linecfg(pin=0, diff=True, nrzi=True,
idle=0, stuff=6)`. `SET LINE` doesn't produce SYNC or EOP: the program sends SYNC as data bits and drives the
SE0 of EOP itself with `SET PINS`.

### Timer, random source and matcher

Three small units per state machine turn the chip from a protocol emulator into a test instrument: it can
measure an unknown signal, inject faults that repeat exactly, and watch a bus for traffic it shouldn't carry.
The host sets them up with the AUX command (`0x7s`, see SPI host interface); `pioemu.py` has a builder for each.

**Timer.** `IN TIMER, n` (IN source 4) reads the state machine cycles since the last `IN TIMER`, then restarts
the count. With prescaler `p` (`cmd_timer(p)`, 0-7) it counts once every `2^p` cycles, so it covers from 20 ns to
about 0.65 ms per count at 50 MHz. `IN TIMER` reads 255 past 255; the count itself goes on to 65535, which
`TIME16` reads whole (see Extension instructions). Measuring a pulse takes four words:

```
wait 1 pin 0
in TIMER, 8      ; restart at the rising edge
wait 0 pin 0
in TIMER, 8      ; ISR = the pulse width, in clock cycles (2 or more) / 2^p
push
```

That is enough for autobaud: measure the shortest pulse over a few bytes.

**Random source.** A 16-bit LFSR, seeded by the host (`cmd_seed()`; 0 counts as 1; reset seed `0xACE1`).
`IN RAND, n` (IN source 5) reads its low byte ANDed with a mask (`cmd_rand_mask()`, default `0xFF`). With `k`
mask bits set, the value is 0 with probability `2^-k`, so `IN RAND, 8` / `MOV X, ISR` / `JMP !X, fault`
takes the fault path that often.

The LFSR moves on only when a value is drawn (8 steps per draw), never with time. The `k`-th draw after
seeding is the same no matter how the program's timing varies, for example a slower host or a bus that
answers later. So a seed reproduces a run's faults exactly, on hardware as well as in simulation. A CTRL state
machine reset leaves the LFSR alone, so seed first, then reset and run.

**Jitter.** With a jitter mask (`cmd_jitter(m)`, 1-7), every instruction's delay grows by `random & m`
cycles, up to 7 more. That shakes the timing of any program, unchanged, to show how a peer copes with
a sender that is slow or uneven. Each instruction with jitter is one draw from the random source.

**Matcher.** Watches every byte the program pushes, at bus speed. It also sees a byte that a non-blocking
`PUSH` drops because the RX FIFO is full, so it keeps up even when the host can't. A sniffer program
(a receiver that never drives the bus) decodes the bytes, and the matcher judges them. Four rules
(`cmd_rule()`), each:

| Field | Meaning |
|---|---|
| value, mask | The byte matches when it equals value in the mask bits |
| pos | Its position in the frame, 0-14, or 15 for any. `MOV FRAME, src` (MOV destination 3) starts a frame at position 0 |
| chain | Only after rule `r-1` hit an earlier byte of this frame (rule 0 ignores it) |
| trip | A hit trips the matcher |

A hit sets the rule's hit flag until the next frame. What a trip does is set with `cmd_matcher()`:

- Set an IRQ flag. Another state machine can `WAIT 1 IRQ` on it and drive a pin, to reset the device under
  test or open a bus switch. The host sees the flag with SELECT.
- Or set a global event flag (`cmd_matcher(event=f)`), which a state machine in either block can wait on:
  a match in one protocol starts a fault program on another.
- Halt the state machine, so the bytes up to the match stay in the RX FIFO for the host to inspect.

Tripped rules stay flagged until the next `cmd_matcher()`, and `cmd_match_read()` returns them with the hit
flags. For example, "a write to register `0x10` of the EEPROM at `0x50`" on an I2C sniffer is rule 0:
`0xA0` at position 0, and rule 1: `0x10`, chained, with trip.

### Four state machines in two blocks

SM0-SM3 are identical. Each has its own registers, FIFOs, clock divider, bit clock, line coder, CRC unit and
EXEC register, and the host sets each one up separately with SELECT. SM0 and SM1 form block 0, SM2 and SM3
block 1. The two state machines of a block share its instruction memory, four IRQ flags and CRC setups; all
four share the pins and the event bus.

- **Programs.** Each block's instruction memory holds 256 words in eight banks. The first state machine of a
  block starts in bank 0 and the second in bank 1 by default (their home banks, set with SMCFG). A program of up
  to 32 words stays in its bank; a longer one far jumps between banks of its block. SMCFG can point both state
  machines of a block at the same bank, so two copies of one protocol need the program loaded only once. Bank
  numbers are per block, so a program runs the same in either block.
- **Pins.** Programs use state machine pins 0-7, and the pin base in SMCFG says where those are: state machine
  pin `i` is physical pin `(i + base) mod 8`, for inputs and outputs alike. With base 4, a program written for
  pins 0-2 uses `ui_in[6:4]` and `uo_out[6:4]`, and its side-set pin 1 is physical pin 5. OWNER chooses which
  state machine drives each physical pin (including its pad and PINDIRS bit); all of them read every pin.
- **IRQ flags.** `IRQ SET n` and `IRQ CLEAR n` (`n` = 0-3) set and clear a flag of the block, which both its
  state machines and the host see (the host reads both blocks' flags after a SELECT command, and sets them with
  EXEC). A CTRL reset of a state machine clears its block's flags.
  `WAIT 1 IRQ n` waits for flag `n` and clears it as it continues, so each `IRQ SET` releases one waiter.
  `WAIT 0 IRQ n` waits until the flag is clear, so a state machine can raise a flag and then wait until the
  other has taken it. A set wins over a clear in the same cycle. Unlike RP2040, the IRQ instruction's wait bit is
  ignored: follow `IRQ SET n` with `WAIT 0 IRQ n` instead. `WAIT 1 IRQ n` with index bit 3 set (`keep`) leaves
  the flag set.

For example, four UARTs on pins 0, 2, 4 and 6, one copy of the program per block:

```python
import pioemu as P
send(P.cmd_select(P.SM0 | P.SM2))
send(P.cmd_write_imem(0, P.padded(P.UART_TX)))   # bank 0 of both blocks
for k, sm in enumerate((P.SM0, P.SM1, P.SM2, P.SM3)):
    send(P.cmd_select(sm))
    send(P.cmd_smcfg(base=2 * k, bank=0))        # SM k: pins 2k-2k+1, bank 0
send(P.cmd_owner(*P.owner_masks({0: 0, 2: 1, 4: 2, 6: 3})))
send(P.cmd_select(P.SM_ALL))
send(P.cmd_ctrl(P.CTRL_RUN))                     # all four start on the same clock
```

The status outputs on `uio[6:4]` are SM0's.

### Extension instructions

RP2040's `PUSH` and `PULL` leave bits 4:0 at 0. With bit 4 set, the same opcode carries eight more
instructions: bits `[7:5]` pick the operation and `[3:0]` are its argument (`pioemu.ext()` and the builders
below). Every program written before still runs. They were chosen to keep each one a single step that a
protocol program needs, rather than to grow the state machine into a general processor: there is still no
general-purpose register file, no arithmetic on memory and no interrupts.

| `[7:5]` | Instruction | `pioemu` | Effect |
|---|---|---|---|
| 0 | `WAIT EDGE` | `wait_edge(rising, pin)` | Stall until pin `[2:0]` changes to `[3]` (1: rising). A pin already at that level doesn't release it: it waits for an edge, not a level |
| 1 | `WAIT ANY` | `wait_any(src, clear)` | Stall until any bit of the mask in X is set in source `[1:0]` (0 the global event flags, 1 the pins high, 2 the pins low, 3 the block's IRQ flags); then X = the bits that matched. `[2]`: also clear the event / IRQ flags that matched |
| 2 | `TMO` | `tmo(arm)` | `[0]` = 1 starts the timeout; 0 stops it. Both clear T (below) |
| 3 | `TIME16` | `time16()` | `{Y, X}` = the timer's full 16 bits (it counts to 65535 and stops there), then restart it, like `IN TIMER` |
| 4 | `MATCH` | `match(clear)` | Run the matcher on ISR as a `PUSH` would, without pushing: Z = a rule hit, C = the matcher tripped (`SKIP` tests them). `[0]`: then empty ISR |
| 5 | `LOAD` | `mem_load(dest, inc)` | OSR (or ISR with `[1]`, either left full) = data memory byte `{Y[2:0], X}`. `[0]`: then `{Y, X}` += 1. Stalls until the byte is back: 3 cycles when the memory is free |
| 6 | `STORE` | `mem_store(src, inc)` | Data memory byte `{Y[2:0], X}` = ISR (or OSR with `[1]`). `[0]`: then `{Y, X}` += 1. Completes at once into a one-byte write buffer; a second `STORE` waits while that is still full |
| 7 | `PEEK` | `peek(dest, block)` | X / Y / ISR / OSR (`[1:0]`) = the byte the next `PULL` would take, which stays where it is. `[2]`: if there is none, go on and leave the register alone; otherwise stall |

**Timeout.** `TMO 1` loads a counter with the limit the host set (AUX `0x76`, `{hi, lo}`, 1-65535) and counts it
down once every `2^p` state machine cycles (AUX `0x77`, `p` = 0-7; `cmd_timeout(ticks, p)` sends both). When it
reaches 0 it sets the T flag, and from then on every stall gives up: `WAIT` (any source), a blocking `PUSH` or
`PULL`, `WAIT EDGE`, `WAIT ANY` (X = 0) and a blocking `PEEK` go on to the next instruction without their
effect. `SKIP T` (cond 8) and `SKIP NT` (cond 9) test it. The timeout covers a whole sequence, not one
instruction, so a receiver can bound a frame with one `TMO`:

```
tmo 1
wait 0 pin 0     ; start bit, or give up
...              ; the frame, every wait bounded by the same timeout
skip nt
jmp timed_out
tmo 0            ; done in time: stop it
```

A `WAIT SYNC` that times out leaves the barrier. DMASTAT (below) shows T to the host.

**WRAP.** WRAP (`0xC7`, `cmd_wrap(bottom, top)`) gives each state machine RP2040's `.wrap`: an instruction at
word `top` that doesn't jump goes on at word `bottom` instead of `top + 1`, so a loop costs no `JMP` cycle.
`cmd_wrap()` turns it off (the default).

### Instruction memory

Each block's 256 words are one IHP SG13G2 dual-port SRAM macro, `RM_IHPSG13_2P_256x16_c2_bm_bist`
(420 × 137 µm). It replaced 128 words of latches: twice the words in about half the area (63,000 µm² per block
with its fetch logic, against 117,000 µm² for the latches and their two 128:1 read multiplexers). It is faster
too: the worst path still starts at the instruction memory, but after place and route the slack at 50 MHz went
from +3.5 to +4.5 ns at the typical corner (and from -6.4 to -3.0 ns at the slow, 125 °C corner).

An SRAM reads synchronously, so each state machine presents the address it runs next (its PC's next value) and
the macro registers that word on the same edge the PC moves. The word is ready in the cycle the PC points at
it: no fetch bubble, and programs run exactly as fast as before. Port A feeds the first state machine of the
block and port B the second. A port reads only when its state machine moves to a new word, so a state machine
that is waiting, delaying or halted leaves its port free.

WRITE_IMEM (allowed while running) goes through the fetch unit: the word waits for a free port, one whose state
machine stays on its word that cycle, avoiding a same-address collision with the other port. Only when both state
machines of the block run new words every cycle for 8 cycles does a write take port A anyway; the first state
machine then loses one cycle. A state machine sitting on a word that is rewritten runs the new word next. The
SPI host writes at most one word every 128 clocks, so writes never queue behind each other.

Reset must last at least one clock edge, so the macro can fetch each state machine's first word (Tiny Tapeout
holds reset for many cycles).

### Event bus

The event bus links all four state machines, in both blocks, and the host. Every state machine sees it on the
same clock edge.

**Event flags.** Eight global flags, next to each block's four IRQ flags. `IRQ SET`/`CLEAR` with index bit 4
set (`pioemu.event(f)`) sets or clears global flag `index[2:0]`; `WAIT 1`/`0 IRQ` with index bit 4 set
(`pioemu.wait_event()`) waits for one. The host sets, clears and reads them with EVENT (`0x81`,
`cmd_event()`), and a matcher trip can set one. Uses:

- Start several engines on the same cycle: each waits with `WAIT 1 EV f keep` (index bit 3: the flag stays
  set, so it releases every waiter), and the host or a state machine sets `f`.
- Pass events between protocols: a CAN receiver sets a flag when it sees an error frame, and a UART on the
  other block reports it.
- Trigger fault injection from a match in another block (see the matcher).

**Barrier.** `WAIT SYNC` (WAIT source 3, `pioemu.wait_sync()`) stalls until every state machine in the barrier
mask (SYNC, `0x82`, `cmd_sync(mask)`) has reached a `WAIT SYNC`; then they all continue on the same clock
edge, however late each arrived. An arrival and a release are held until used, so a state machine on a slow
clock divider can't miss either. SYNC returns `{released[3:0], arrived[3:0]}`, so the host can see who is
still missing. A barrier mask of 0 turns the barrier off (a `WAIT SYNC` then waits forever).

**Byte channels.** Four 4-byte FIFOs between state machines. ROUTE (`0xC3`, `cmd_route()`) sends a state
machine's `PUSH`es into a channel instead of its RX FIFO, and/or takes its `PULL`s from a channel instead of its
TX FIFO. The program sees the channel as its FIFO, full and empty, blocking and status bits included, so the
protocol programs bridge to each other unchanged. A UART receiver on SM0 pushing to channel 0, and a UART
transmitter on SM2 pulling from it, repeat every byte without the host:

```python
send(P.cmd_select(P.SM0)); send(P.cmd_route(push_ch=0))   # UART_RX loaded on SM0
send(P.cmd_select(P.SM2)); send(P.cmd_route(pull_ch=0))   # UART_TX loaded on SM2
```

If two state machines push to (or pull from) one channel in the same cycle, the lower-numbered one goes first
and the other sees the channel full (empty) for that cycle. CHAN (`0x83`, `cmd_chan()`) flushes channels and
returns `{full[3:0], empty[3:0]}`. The host's STATUS still shows the state machine's own FIFOs.

### Pins

`ui_in` is the input pins (`WAIT`, `IN`, `MOV`). `uo_out` is the output pins (`SET`, `OUT`, `MOV`). This section
uses state machine pin numbers with pin base 0, the default; see Four state machines in two blocks for
other bases. `SET PINS` zero-extends its 5-bit immediate, so it also clears `uo_out[7:5]`. Use `OUT PINS` or `MOV PINS` to drive
the upper pins.

`uo_out` is always driven, because Tiny Tapeout's dedicated outputs have no output enable. For lines that have
to both transmit and receive, state machine pins 0-3 can each also use a bidirectional pad:

| Pin | Pad |
|-----|-----|
| 0 | `uio[7]` |
| 1 | `uio[6]` |
| 2 | `uio[5]` |
| 3 | `uio[4]` |

The host sets each pad's mode with PINCFG (`0x80`, then one byte: 2 bits per pin, pin 0 in bits 1:0). The
program controls each pad through its PINDIRS bit (`SET PINDIRS` or `OUT PINDIRS`) and its pin value:

| Mode | Value | Pad | Pin reads |
|------|-------|-----|-----------|
| Off | 0 | Not used by the pin. `uio[6:4]` show `RUNNING`, `RX_NOT_EMPTY`, `TX_FULL` | `ui_in` |
| Push-pull | 1 | Drives the pin's value while its PINDIRS bit is set; released (high impedance) otherwise | The pad, always |
| Open drain | 2 | Pulls low while the PINDIRS bit is set and the pin is 0; released otherwise. Never drives high | The pad while PINDIRS is set, `ui_in` otherwise |
| Input | 3 | Never driven | The pad, always |

After reset, PINCFG is `0x02`: pin 0 is open drain on `uio[7]` and pins 1-3 are off, so the status outputs work
as before. Only `rst_n` resets PINCFG.

- Open drain suits I2C SDA: a released line is pulled high by an external resistor, and the program reads the
  bus as it really is, including another device pulling it low.
- Push-pull suits half-duplex lines that are driven both ways and then handed over, such as USB D+/D-,
  1-Wire with a strong pull-up, or SWDIO.
- `uo_out[0-3]` still show the values written to pins 0-3, whatever the pad mode.
- PINDIRS bits 7:4 have no effect.

PINCTL (`0xC1`, `cmd_pinctl()`) sets three more things per state machine:

- **Side-set pin** (`[2:0]`, default 1): any state machine pin.
- **Release while halted** (`[3]`): while the state machine is halted (CTRL, or the matcher), its PINDIRS read
  as 0, so every pad it drives lets go of the line; they drive again when it runs. A halted I2C or SWD engine
  then can't hold the bus.
- **Input map** (`[4]`): inputs come through INMAP (`0xC2`, `cmd_inmap()`) instead of the pin base rotation.
  State machine pin `i` reads physical pin `map[i]`, any of the eight, so a program's inputs can sit anywhere
  (and two state machine pins can read the same physical pin). `JMP PIN0`/`PIN1`, `WAIT`, `IN PINS` and the
  bit clock all see the mapped pins. Outputs still use the pin base and OWNER.

All output pins reset high (`0xFF`), on `rst_n` and on a CTRL state machine reset. High is the idle level of UART
TX, SPI `CS_N`, I2C SCL and a released SDA, so nothing looks active before a program runs. Because pin 0 is
already high, setting a PINDIRS bit leaves an open-drain line released. If a program clears pin 0 first, set it
high again before setting `PINDIRS[0]`, or the line is pulled low for a cycle.

`ui_in` and the pads `uio[7:4]` pass through 2-flop synchronizers, so inputs from another clock domain are safe to sample.
The state machine sees every input 2 cycles after it changes: a `WAIT` completes 3 cycles after its pin changes,
and a pad read sees the state machine's own drive 2 cycles late. The protocol programs' timing
allows for this, including two chips talking to each other, where the delay applies at both ends.

The `uio` pins are an SPI host interface, laid out as a standard SPI Pmod. The host uses it to load the program,
write the TX FIFO, read the RX FIFO, and start or stop the state machine.

### Data memory

The four state machines and the host share 2048 bytes: one IHP SG13G2 single-port SRAM macro,
`RM_IHPSG13_1P_1024x16_c2_bm_bist` (1024 × 16 bits, 237 × 336 µm), used a byte at a time through its byte
write mask. It takes one access a cycle. The host goes first (it asks at most once every few SPI bits); the state machines take turns,
round robin. A read returns one cycle after its turn.

**Buffers.** Each state machine has an RX and a TX buffer in the memory: a base address and a length (1-2048),
set by RXBUF (`0xC4`, `cmd_rxbuf(base, len, ring)`) and TXBUF (`0xC5`, `cmd_txbuf()`). ROUTE bit 3 sends its
`PUSH`es to the RX buffer instead of its RX FIFO, and bit 7 takes its `PULL`s from the TX buffer instead of
its TX FIFO. The program sees the buffer as its FIFO (full, empty, blocking and status bits), so every protocol
program can capture into, or play out of, a 2 KB buffer unchanged:

- RX, stop mode: full after `len` bytes; a blocking `PUSH` then waits until the host empties it (RXBUF again,
  or a CTRL FIFO flush). Ring mode: wraps round and never fills, so it keeps the last `len` bytes (a capture
  that stops on a trigger); `rx_wrapped` records that it went round.
- TX, stop mode: empty after `len` bytes. Ring mode: plays them round and round (a pattern generator). The
  buffer reads the next byte ahead, so a `PULL` usually takes it without waiting (back-to-back `PULL`s wait
  a cycle or two for the next one). Write the data before TXBUF.
- Each buffer keeps a mark, as the FIFOs do with transactions on, and `SET FIFO` acts on it always: RX commit
  / discard, TX commit / rewind / flush (resend a frame from the buffer without the host).

DMASTAT (`0xC6`, `cmd_dma_status()`, decoded by `dma_status()`) returns 8 bytes: `{rx_wrapped, T, 0, 0,
rx_count[11:8]}`, `rx_count[7:0]`, the RX mark, the TX count, the TX mark (each `{0000, [11:8]}`, `[7:0]`).
RXBUF, TXBUF, a CTRL FIFO flush and a state machine reset start the counts and marks at 0.

**Direct access.** `LOAD` and `STORE` (see Extension instructions) read and write any byte, at `{Y[2:0], X}`:
lookup tables, descriptors, or a frame assembled out of order. The host reads and writes with MEM_ADDR
(`0x84`, `{hi, lo}`), MEM_WRITE (`0x85`, data bytes) and MEM_READ (`0x86`, one dummy byte per byte), at an
address that counts on and wraps at 2048; send MEM_ADDR as a transaction of its own before a MEM_READ. The host
reads one byte ahead, and a write to that byte by anyone refreshes it, so it never sees a stale byte.

```python
send(P.cmd_mem_addr(0x400)); send(P.cmd_mem_write(frame))   # a frame to send
send(P.cmd_txbuf(0x400, len(frame)))
send(P.cmd_route(pull_ch=P.MEM))                            # UART_TX now sends it, without the host
```

Fit: the third macro sits between the two instruction memories. After place and route (LibreLane 3.0.5) the
standard cells take 588,000 µm² and the three macros 195,000 µm² of the 1724 × 711 µm die, 65% utilization,
with no routing DRC, LVS or antenna errors. The worst path is still the next-PC address into an instruction
memory, now longer by the WRAP multiplexer and the new stall conditions: setup slack at 50 MHz is +3.3 ns at
the typical corner and -5.3 ns at the slow, 125 °C corner (from +4.5 and -3.0 ns before the data memory and the
extension instructions).

### SPI host interface

| Pin      | Direction | Signal |
|----------|-----------|--------|
| `uio[0]` | in  | `CS_N` |
| `uio[1]` | in  | `MOSI` |
| `uio[2]` | out | `MISO` |
| `uio[3]` | in  | `SCK` |
| `uio[4]` | out | `TX_FULL`, or pin 3's pad (USB device pull-up) |
| `uio[5]` | out | `RX_NOT_EMPTY`, or pin 2's pad (USB D-) |
| `uio[6]` | out | `RUNNING`, or pin 1's pad (USB D+) |
| `uio[7]` | in/out | State machine pin 0, open drain (only while `PINDIRS[0]` is set) |

SPI mode 0 (CPOL=0, CPHA=0), MSB first, single device. SCK is sampled on the system clock, so it must be at most
`clk / 8` (about 6 MHz at 50 MHz; 5 MHz is a safe choice).

Each transaction is one `CS_N`-low period. The first byte is a command, `{op[3:0], arg[3:0]}`. While the command
shifts in, `MISO` returns the status byte.

| Command | Name | Following bytes | Effect |
|---------|------|-----------------|--------|
| `0x00` | STATUS | none | Clears the sticky `TX_OVF` and `RX_UDF` flags after reporting them |
| `0x1a` | WRITE_IMEM | `{hi, lo}` per word | Writes words at address `a`, `a+1`, ... (wraps at 32) in the bank of each selected state machine. Allowed while running |
| `0x5a` | WRITE_IMEM | `{hi, lo}` per word | The same, starting at address `16 + a` |
| `0x60` | CLKDIV | `{hi, lo}` | The state machine executes one instruction every `{hi, lo} + 1` clocks (default 0: every clock). Takes effect at once, even while running. Only `rst_n` resets it |
| `0x7s` | AUX | see effect | Timer, random source and matcher (see Timer, random source and matcher). `s = 0`: seed, `{hi, lo}`. `1`: RAND mask, 1 byte (default `0xFF`). `2`: jitter mask, 1 byte, bits 2:0 (default 0, off). `3`: timer prescaler, 1 byte, bits 2:0. `4`: matcher setup, 1 byte `{flag[2], global, halt, IRQ on, flag[1:0]}` (with `global`: event flag `flag[2:0]`, else block IRQ flag `flag[1:0]`); also clears the tripped-rule flags. `5`: nothing (readback only). `6`: timeout limit, `{hi, lo}`. `7`: timeout prescaler, 1 byte, bits 2:0 (see Extension instructions). `8`-`B`: rule `s - 8`, 3 bytes: value, mask, `{enable, -, trip, chain, pos[3:0]}`. Every data byte returns `{tripped rules[3:0], hit rules[3:0]}` |
| `0x20` | WRITE_TX | data bytes | Pushes each byte into the TX FIFO. A byte sent while the FIFO is full is dropped and sets `TX_OVF` |
| `0x30` | READ_RX | one dummy byte per byte read | Pops one byte from the RX FIFO per byte clocked out. Reads while empty return `0x00` and set `RX_UDF` |
| `0xAs` | CRC | 4 bytes, MSB first | CRC setup, MSB-aligned to bit 31: `s = 0` polynomial, `1` start value, `2` check value. `s = 4`-`6`: the same for setup B (its top 16 bits). One set per block, with no reset: write it before use |
| `0x9p` | BITCLK | none, or `{hi, lo}` | `p = {resync, pin[2:0]}`: re-align the bit clock on transitions of state machine pin `pin` while `resync` is set. `{hi, lo}`: bit clock period in quarter state machine cycles (default 40: 10 cycles per bit) |
| `0xB0` | LINECFG | 2 bytes, `[7:0]` then `[11:8]` | Line coder setup (see Line coder). Default 0 |
| `0x80` | PINCFG | 1 byte | Pad modes of pins 0-3, 2 bits each (see Pins). Default `0x02` |
| `0x81` | EVENT | `{set, clear}` | Global event flags to set, then to clear (a set wins). Each data byte returns the flags (see Event bus) |
| `0x82` | SYNC | 1 byte | Barrier mask, bit `k` = SM `k` (default 0, off). Returns `{released[3:0], arrived[3:0]}` |
| `0x83` | CHAN | 1 byte | Byte channels to flush. Returns `{full[3:0], empty[3:0]}` |
| `0x84` | MEM_ADDR | `{hi, lo}` | The host's data memory address (0-2047; see Data memory) |
| `0x85` | MEM_WRITE | data bytes | Writes each byte at the address, which counts on |
| `0x86` | MEM_READ | one dummy byte per byte read | Returns the byte at the address, which counts on |
| `0x4c` | CTRL | none | `c[0]`: running ← `c[0]`. `c[1]`: execute one instruction. `c[2]`: reset the state machine (PC, registers, pins, flags, its barrier state, all four IRQ flags of its block; not the program). `c[3]`: flush both FIFOs |
| `0xC0` | SMCFG | 1 byte | `[2:0]` pin base, `{[6], [4:3]}` home IMEM bank (0-7), `[5]` FIFO transactions (see Four state machines in two blocks). Default: base 0, the first state machine of each block bank 0, the second bank 1, no transactions |
| `0xC1` | PINCTL | 1 byte | `[2:0]` side-set pin (default 1), `[3]` release PINDIRS while halted, `[4]` input map on (see Pins) |
| `0xC2` | INMAP | 3 bytes, LSB first | State machine pin `i` reads physical pin `map[3i+2:3i]` (with PINCTL `[4]`). Default: pin `i` reads pin `i` |
| `0xC3` | ROUTE | 1 byte | `[2]`: `PUSH` goes to channel `[1:0]`; `[6]`: `PULL` comes from channel `[5:4]` (see Event bus). `[3]`: `PUSH` goes to the RX buffer, `[7]`: `PULL` comes from the TX buffer (see Data memory; these win over a channel). Default 0: the FIFOs |
| `0xC4` | RXBUF | 4 bytes | RX buffer: base `{hi, lo}`, `{ring, 0000, len[10:8]}`, `len[7:0]` (0 means 2048). Restarts its count and mark |
| `0xC5` | TXBUF | 4 bytes | TX buffer, the same layout |
| `0xC6` | DMASTAT | 8 to read | The buffers' counts and marks, and T (see Data memory) |
| `0xC7` | WRAP | 2 bytes | `{enable, 00, bottom[4:0]}`, `top`: see Extension instructions. Default off |
| `0xD0` | OWNER | 1 or 2 bytes | Physical pin `k` is driven by state machine `{second[k], first[k]}` (one byte: the second is 0, so bit `k` picks SM1 over SM0). Default 0 (SM0 drives every pin) |
| `0xEm` | SELECT | none, or 1 to read | `m[k]`: SM `k`. The state machines that later commands go to, until the next SELECT. Default SM0. A following byte returns the IRQ flags, block 0 in `[3:0]` and block 1 in `[7:4]` |
| `0xF0` | EXEC | `{hi, lo}` | The selected state machines run this instruction once, next, even while halted. The PC doesn't advance (a jump still jumps). One with an EXEC still pending refuses it. Each data byte returns `{refused[3:0], pending[3:0]}` |
| `0xF1` | EXEC_STATUS | 1 to read | Returns `{refused[3:0], pending[3:0]}`, then clears the refused flags |

SELECT applies to WRITE_IMEM, WRITE_TX, READ_RX, CTRL, CLKDIV, AUX, BITCLK, CRC, LINECFG, SMCFG, PINCTL, INMAP,
ROUTE, RXBUF, TXBUF, DMASTAT, WRAP and EXEC; each state machine has its own copy of everything these set, except the CRC setups (one per
block). With both selected, writes go to both, which starts them on the same
clock (`0xE3`, then `0x41`). STATUS and READ_RX read the lowest-numbered selected state machine.
PINCFG, OWNER, EVENT, SYNC, CHAN and the MEM commands are shared. After reset SM0 is selected, so a host that never sends SELECT
drives SM0 alone.

Every command code is in use; the low nibble of PINCFG, SMCFG and EXEC picks among related commands, and
bytes after a command that doesn't take them are ignored until `CS_N` goes high. Every CTRL command writes the run bit, so `0x44` (reset)
also halts. Common CTRL bytes: `0x41` run, `0x40` halt, `0x42` single-step, `0x4C` halt + reset + flush.

Status byte, MSB first: `{RUNNING, TX_FULL, TX_EMPTY, RX_FULL, RX_EMPTY, TX_OVF, RX_UDF, 1}`, for the state
machine STATUS reads (`TX_OVF` and `RX_UDF` are shared). Bit 0 is always 1,
so reading `0x00` or `0xFF` means no device is responding. After reset the status is `0x29`.

If `CS_N` rises in the middle of a byte, that partial byte is discarded. In a READ_RX, a byte is popped from the
FIFO as soon as its first bit is clocked out, so aborting partway through a byte loses that byte.

### Protocol programs

[`host/pioemu.py`](../host/pioemu.py) contains seven programs, an assembler, and the helpers that frame each
program's FIFO data. It runs unchanged on CPython and MicroPython. Every program fits in the 32-word instruction
memory. All but `UART_RX_BITCLK` run at one bit per 10 clock cycles, which is 5 MHz at a 50 MHz clock;
`UART_RX_BITCLK` runs at whatever rate the bit clock is set to.

| Program | Words | Outputs | Inputs | Host writes (TX FIFO) | Host reads (RX FIFO) |
|---------|-------|---------|--------|------------------------|----------------------|
| `UART_TX` | 8 | `uo[0]` TX | | Data bytes | |
| `UART_RX` | 9 | | `ui[0]` RX | | Received bytes |
| `UART_RX_BITCLK` | 11 | | `ui[0]` RX | | Received bytes. Set up with `cmd_bitclk(cycles_per_bit, resync_pin=0)` |
| `SPI_CONTROLLER` | 14 | `uo[0]` MOSI, `uo[1]` SCK, `uo[2]` CS_N | `ui[0]` MISO | `spi_frame(data)`: count − 1, then data | One byte read on MISO per byte sent |
| `SPI_TARGET` | 13 | `uo[0]` MISO | `ui[0]` MOSI, `ui[1]` SCK, `ui[2]` CS_N | Reply bytes (0x00 when empty) | Bytes received on MOSI |
| `I2C_CONTROLLER` | 15 | `uio[7]` SDA (open drain), `uo[1]` SCL | | `i2c_frame(writes, reads)`: bit count − 1, then the packed bitstream | Every bit sampled on SDA; `i2c_decode()` gives the ACKs and read data |
| `I2C_TARGET` | 28 | `uio[7]` SDA (open drain) | `ui[1]` SCL | | Each received byte, address first |

**UART** is 8N1, LSB first. `UART_TX` sends bytes back to back while its FIFO has data. `UART_RX` samples the middle
of each bit and waits for the stop bit before looking for the next start bit.

**SPI** is mode 0, MSB first. The controller keeps `CS_N` low for a whole frame and transfers in both directions at
once. If the host falls behind, the controller pauses with SCK low, which SPI allows. The target moves MISO to
the next bit 6 cycles after each SCK rise, which is 1 cycle after the fall at the full rate. It needs at least 10
cycles from `CS_N` falling to the first SCK rise, and about 8 cycles between the last SCK fall of one byte and
the first rise of the next. The controller leaves 14 and 10.

**I2C** uses `uio[7]` for SDA (open drain; it needs a pull-up) and drives SCL push-pull on `uo[1]`. The controller
sends START, clocks out the host's bitstream, then sends STOP. The bitstream holds each written byte followed by a
released ACK slot, and each read byte as 8 released bits followed by the controller's ACK or NACK. Every bit is
sampled at the end of SCL high, 4 cycles after the rise, and returned through the RX FIFO, so the host gets the
target's ACKs and any read data. Sampling late leaves room for a target that drives its ACK a few cycles after
SCL falls, such as a second chip.
If the host can't keep up with a transaction longer than the TX FIFO, SCL is held low (or high, at an RX FIFO
stall) until it catches up. Repeated START isn't supported; use STOP and a new START.

The I2C target only receives. It ACKs every byte, including any address, and pushes each byte, address
first, into the RX FIFO. It follows the bus on its own, with no re-arming between transactions. While SCL is
high it watches SDA with `JMP PIN0`/`JMP PIN1`: SDA rising is a STOP, which returns it to idle, and SDA falling
is a repeated START, which starts a new address byte. Two limits come from the timing:

- It doesn't watch the 8th bit of each byte, because its ACK has to be on SDA before the next SCL rise. STOP
  and repeated START normally come after an ACK, so they are seen. A controller that aborts a byte with a STOP
  on its 8th bit confuses the target until the next START.
- SDA must change at least one clock cycle after SCL falls. `I2C_CONTROLLER` waits 2.

### Low-speed USB

Low-speed USB (1.5 Mbit/s) runs as a state machine program, as a host or as a device:
[`host/usbpio.py`](../host/usbpio.py) holds both programs and a driver for them, and
[`host/usbls.py`](../host/usbls.py) builds the packets. USB needs replies within about 5 µs of a packet, much
faster than an SPI host can manage, so the programs handle everything time-critical on the chip:

- SYNC, NRZI coding, bit stuffing and EOP, through the line coder, with D- as D+'s complement;
- clock recovery from the bit clock, which re-aligns on every transition, so a peer 1.5% off is fine;
- CRC5 and CRC16 checks, with the CRC unit's two setups;
- the handshake after each packet, and the device's reply to IN.

Both roles use pins 1-3 on push-pull pads (state machine pin base 1):

| Pin | USB |
|-----|-----|
| `uio[6]` | D+ |
| `uio[5]` | D- |
| `uio[4]` | Device: drives high to connect. A 1.5 kΩ resistor from here to D- tells the host a low-speed device is there |

A host also needs 15 kΩ pull-downs on D+ and D-. The state machine clock must be 12.5 MHz or more.

**Host** (SM0, 112 words). `Host.transaction(token, data)` writes the packets to the TX FIFO (a token and up to
8 data bytes fit in its 16 entries; the program adds SYNC), then sets IRQ flag 2 to start, so a slow host never
leaves a packet half written. The program sends them and waits up to 18 bit times for the reply. A DATA reply with a good CRC is ACKed by the program. The result is the reply (or a timeout,
or a bad packet). `keepalive(True)` sends an EOP every 1 ms while idle, and `bus_reset(True)` holds SE0.

**Device** (SM0, 120 words; SM1, 7 words). The program answers tokens sent to its address on its own:

- **IN:** if a reply is armed for that endpoint (`arm(packet, ep)`), it sends it, otherwise NAK. The host's ACK
  frees the reply (`in_done()`); without one, the reply is resent on the next IN (a FIFO rewind). Arming a STALL
  handshake stalls that endpoint.
- **SETUP / OUT:** it receives the DATA packet that follows, checks its CRC, and ACKs it, storing the token and
  packet for the firmware (`received()`). After that it NAKs further OUTs until the firmware calls `accept()`.
- Tokens for other addresses, and packets with bad CRCs, get no reply.
- SM1 watches the bus for a reset (SE0 for 8 bit times); `bus_reset()` reports it and resets the address to 0.

Replies start about 2.7 bit times after the end of a packet; USB allows 2 to 7.5. The firmware manages data
toggles (DATA0/DATA1), retries and the control-transfer stages, and applies a new address with
`set_address()` after the status stage of SET_ADDRESS.

Fault injection: `Host(ack_loss=k, seed=s)` loads a host program that drops each ACK with probability `2^-k`
(an `IN RAND` before it). The device then resends its reply until an ACK gets through, which tests a device's
retry handling. The same seed drops the same ACKs. `cmd_jitter()` on either side shakes the bit timing
with no program change.

### CAN

Classical CAN (2.0A, 11-bit identifiers) was added after the RTL was finished, as programs only:
[`host/canpio.py`](../host/canpio.py). Nothing in the chip is specific to CAN. The line coder stuffs a bit of the
opposite value after 5 equal bits, the CRC unit checks CRC15, and the bit clock re-aligns on the bus edges. The
two state machines split the work (122 of a block's 256 words):

- **SM0** sends the frame the host queued, reading every bit back from the bus. If it reads dominant while sending
  recessive, it has lost arbitration: it stops driving, rewinds the TX FIFO, and sends the frame again once the
  bus is free. It also drives the ACK slot for SM1, since SM0 owns the pin.
- **SM1** receives every frame, destuffs it, checks its CRC, and ACKs good frames from other nodes. It hands each
  good frame to the host and drops bad ones (no ACK). It tells SM0 when the bus has been recessive for 11 bits.

| Pin | Signal |
|-----|-----|
| `uio[7]` | The bus, open drain (a wired-AND line); or, with `setup(pad=False)`, TXD on `uo[0]` and RXD on `ui[0]` for a CAN transceiver |

```python
import canpio as C
can = C.Can(sm_hz, bitrate=500_000)   # the clock divider keeps 24-64 cycles per bit
run(can.setup())
run(can.send(0x123, [1, 2, 3]))       # True once ACKed (False: no other node ACKed it)
run(can.received())                   # [(ident, data, rtr), ...]
```

The host builds each frame, CRC included, and SM0 adds the stuff bits.

Both the USB and CAN drivers take `block=1` to run in SM2 and SM3 instead, so one chip can run USB in block 0 and
CAN in block 1 at once: their pins don't overlap (USB on `uio[6:4]`, CAN on `uio[7]`). Pass `pins=False` to
both setups and send PINCFG and OWNER once for the two (`test/test_multi.py` shows how). Not handled: extended (29-bit) frames are
dropped, and no error or overload frames are sent. A bad frame is dropped, and a lost or broken transmission is
retried.

### More protocols as programs

These were added after the RTL was finished, as programs and host drivers only. Each module's docstring has
the details. Each driver is a set of generators that yield SPI transactions, so the same code runs from
cocotb (`pioemu.arun`), the JTAG rig or an ESP32 (`pioemu.run`).

| Protocol | Module | Roles (words) | Pins |
|---|---|---|---|
| UART, any frame format | `pioemu.uart_tx_program(fmt)`, `uart_rx_program(fmt)` | TX (10-11), RX (10) | as `UART_TX` / `UART_RX` |
| JTAG | [`host/jtagpio.py`](../host/jtagpio.py) | controller (10), TAP target (52) | as SPI: `uo[0]` TDI, `uo[1]` TCK, `uo[2]` TMS, `ui[0]` TDO; the target is the mirror image |
| SWD | [`host/swdpio.py`](../host/swdpio.py) | host (61), target (59) | SWDIO on `uio[7]` (open drain, needs a pull-up), SWCLK on `uo[1]` / `ui[1]` |
| PS/2 | [`host/ps2pio.py`](../host/ps2pio.py) | device (28), host (32) | DATA on `uio[7]`, CLK on `uio[6]` (both open drain), or CLK on `uo[1]` / `ui[1]` |
| Ethernet (Manchester) | [`host/ethpio.py`](../host/ethpio.py) | transmitter (25), receiver (32) | `uo[0]` / `ui[0]`, single-ended |

- **UART formats.** 5-9 data bits, parity N/E/O/M/S, 1, 1.5 or 2 stop bits (`"7N2"`, `"9N1"`, `"8E1"`). The host
  computes the parity (`uart_tx_bytes()`). The receiver also samples the first stop bit, so `uart_rx_decode()`
  reports parity and framing errors. A character with more than 8 bits after the start bit takes two FIFO
  bytes. Zero stop bits (as in "9N0") aren't supported: without a stop bit, the receiver can't find the next
  start bit.
- **JTAG.** The controller sends TMS and TDI for each TCK, two TCKs per FIFO byte, and returns every TDO sample.
  `scan_ir()` and `scan_dr()` build the TMS sequences. The TAP target follows all 16 TAP states. Its IR
  captures `0001`, its data register shifts out bytes queued in the TX FIFO, and it hands the host the bits of
  every scan. It needs TCK at clk/20 or slower.
- **SWD.** The host runs a whole transaction on the chip: request, turnaround, ACK, then the read or write data
  phase only if the ACK is OK (WAIT and FAULT end it, as the protocol requires). Raw sequences cover line reset
  and the JTAG-to-SWD switch. The target ACKs OK, answers reads from the TX FIFO and hands writes to the host.
  It needs SWCLK at clk/20 or slower.
- **PS/2.** Each transfer starts only once the driver has queued all of it and set IRQ flag 0, so a slow host
  can't stall a frame halfway. The device sends frames when the host has queued bytes and the bus isn't inhibited. It clocks in
  host commands and ACKs them. The host program receives frames and sends commands (inhibit, request to send,
  ACK check). `Ps2` sets the clock divider for a 12.5 kHz PS/2 clock.
- **Ethernet.** Preamble, SFD, frame and FCS in Manchester code, the line code of 10BASE-T. The transmitter
  runs 2 + 3 cycles per bit half, which is 10 Mbit/s at 50 MHz, with the mid-bit transition 10 ns early. The
  receiver needs 20 cycles per bit, so 2.5 Mbit/s at 50 MHz. It follows the sender's clock at every mid-bit
  transition and checks the FCS with the CRC unit (`CRC_ETH32`).

  **Real 10BASE-T traffic is out of reach.** At 10 Mbit/s the TX FIFO drains in 13 µs, much faster than the
  SPI host interface can refill it. So the transmitter can only send frames that fit the FIFO, about 8 bytes
  after the preamble, while a valid Ethernet frame is at least 64 bytes. Receiving needs 20 cycles per bit.
  Full-size frames work at lower bit rates. A real link would also need link pulses, a differential driver
  and the isolation transformer.

## How to test

The design is checked in simulation with cocotb and with formal proofs:

```sh
cd test
make             # instruction set, SPI host interface, reference-model scoreboard
make protocols   # the protocol programs, low-speed USB, CAN, UART formats, JTAG, SWD, PS/2 and Ethernet:
                 # against software peers, and chip to chip
make IMEM_SRAM=1 COCOTB_TEST_MODULES=test_gl,test_spi,test_two_sm,test_features,test_blocks,test_aux,test_improvements,test_dmem
                 # the same with IHP's models of the SRAM macros the chip is built with
make rig         # the DE1-SoC test rig top level, with the testbench playing the ESP32
../formal/run_formal.sh
../tools/harden_local.sh --gl   # the GDS flow (LibreLane, in Docker), then the gate-level tests
```

- `test/pio_model.py` is a Python reference model of the state machine. It is checked against the RTL every
  cycle with random programs.
- `test/test_protocols.py` loads each program over SPI. It runs the program against software models of the far
  end, which check the bit timing, and against a second copy of the chip.
- `test/test_usb.py` tests the USB programs against line-level software models of a host and a device. It
  checks turnaround times and clock tolerance (±1.5%). It also enumerates one chip from the other.
- `test/test_can.py` runs CAN between the two chips and a software CAN node on a wired-AND bus. It checks every
  frame bit for bit (stuff bits included), arbitration, ACKs, frames with a bad CRC or a stuffing error, and a
  transceiver on separate TXD/RXD pins.
- `test/test_blocks.py` runs all four state machines at once and checks each block's own instruction memory and
  IRQ flags, OWNER and SELECT. `test/test_multi.py` runs USB in block 0 and CAN in block 1 of both chips at once.
- `test/test_features.py` and `test/test_two_sm.py` test EXEC, far jumps, status bits, FIFO transactions, CRC
  setup B, the second state machine, pin bases and IRQ flags.
- `test/test_aux.py` tests the timer (pulse widths, prescaler, saturation), the random source (the LFSR
  sequence, independent of timing), jitter, and the matcher (positions, chaining, frames, IRQ, halt, dropped
  bytes). `test/test_usb.py` also runs a host with lossy ACKs against a device chip, twice from one seed.
- `test/test_uart_formats.py`, `test/test_jtag.py`, `test/test_swd.py`, `test/test_ps2.py` and
  `test/test_eth.py` test the programs in More protocols as programs. Each protocol runs against a software
  peer in [`test/proto_models.py`](../test/proto_models.py) that checks the timing as well as the data: a JTAG
  TAP, an SWD target with WAIT and FAULT, a PS/2 host and device, and a Manchester receiver and transmitter
  with a 1% clock error. Each also runs chip to chip.
- `test/test_dmem.py` tests the data memory and the extension instructions: host reads and writes, `LOAD` /
  `STORE` (also at a clock divider), the RX and TX buffers in stop and ring mode with their marks, `PEEK`, the
  timeout on each kind of stall, `WAIT EDGE`, `WAIT ANY`, `TIME16`, `MATCH`, WRAP, and all four state machines
  sharing the memory with the host. The scoreboard's random programs cover them cycle by cycle too.
- `test/test_spi.py`, `test/test_gl.py` and the protocol tests use only the top-level pins, so they can also run
  against the gate-level netlist.

Before tapeout the design can also run on a DE1-SoC FPGA, with an ESP32 as the host. See
[`fpga/de1soc/README.md`](../fpga/de1soc/README.md).

On hardware:

1. Hold `rst_n` low with `CS_N` high, then release it. A STATUS command should return `0x29`.
2. Write the program with WRITE_IMEM, then send CTRL `0x41` to run it.
3. Watch `uo_out`, or feed data with WRITE_TX and read results with READ_RX. `TX_FULL`, `RX_NOT_EMPTY` and
   `RUNNING` on `uio[6:4]` report the status without an SPI transaction.

See the protocol programs table above for which pins each program uses.

## External hardware

- An SPI host, such as the RP2040 on the Tiny Tapeout demo board or any microcontroller connected to the `uio`
  Pmod header. [`host/esp32/pio_host.py`](../host/esp32/pio_host.py) is a MicroPython driver for it.
- For I2C, a pull-up (for example 4.7 kΩ) on `uio[7]` (SDA).
- For CAN, a transceiver (such as an SN65HVD230) with TXD on `uo[0]` and RXD on `ui[0]`; or, between chips on
  one board, `uio[7]` with a pull-up as a wired-AND bus.
- For low-speed USB, D+ on `uio[6]` and D- on `uio[5]` (3.3 V signalling). A host needs 15 kΩ pull-downs on
  both lines and must supply 5 V VBUS to the device. A device needs 1.5 kΩ from `uio[4]` to D-.
