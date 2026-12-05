<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

This project is a small programmable I/O state machine inspired by the RP2040 PIO block. A host loads a short
program into it over SPI, and the program then drives the GPIO pins to emulate a serial protocol. Ready-made
programs for UART, SPI (controller and target) and I2C (controller and target) are described below.

The state machine has:

- A 32-word × 16-bit instruction memory. The program survives `rst_n`.
- 8-bit `X` and `Y` scratch registers.
- An 8-bit input shift register (ISR) and output shift register (OSR).
- A 4-entry TX FIFO (host → state machine, read with `PULL`) and a 4-entry RX FIFO (state machine → host, written with `PUSH`).

Instructions are 16 bits wide: `[15:13]` opcode, `[12:8]` delay/side-set, `[7:0]` arguments.

| Opcode | Instruction | Summary |
|--------|-------------|---------|
| `000`  | `JMP`       | Jump always, or on `!X`, `X--`, `!Y`, `Y--`, `X != Y`, `PIN0` (pin 0 high), `PIN1` (pin 1 high) |
| `001`  | `WAIT`      | Stall until pin `index` matches the polarity |
| `010`  | `IN`        | Shift 1–8 bits from pins / X / Y / NULL / ISR / OSR into the ISR |
| `011`  | `OUT`       | Shift 1–8 bits out of the OSR to pins / X / Y / NULL / PINDIRS / PC / ISR |
| `100`  | `PUSH`/`PULL` | Move the ISR into the RX FIFO, or the TX FIFO into the OSR (with IfFull/IfEmpty and Block flags) |
| `101`  | `MOV`       | Copy a source to a destination, optionally inverted or bit-reversed |
| `110`  | `IRQ`       | Not implemented: executes as a no-op and advances the PC |
| `111`  | `SET`       | Write a 5-bit immediate to pins / X / Y / PINDIRS |

### Delay and side-set

Bits `[12:8]` of every instruction are `{side_en, side_val, delay[2:0]}`:

- `delay` (0–7) adds that many idle cycles after the instruction completes. A stalled instruction (a `WAIT` that
  isn't satisfied, or a blocking `PUSH`/`PULL` on a full or empty FIFO) only starts its delay once it completes.
- When `side_en` is set, `side_val` drives pin 1 (`uo_out[1]`) on the same cycle as the instruction. That's
  typically SCL or SCK. Side-set still applies while the instruction is stalled, and it wins over the
  instruction's own write to pin 1.

This is how the protocol programs keep their bit timing in so few words. For example,
`OUT PINS, 1 side 0 [4]` puts a data bit out with the clock low and holds it for 5 cycles.

### Pins

`ui_in` is the state machine's input pins (`WAIT`, `IN`, `MOV`). `uo_out` is its output pins (`SET`, `OUT`, `MOV`).
`SET PINS` zero-extends its 5-bit immediate, so it also clears `uo_out[7:5]`. Use `OUT PINS` or `MOV PINS` to drive
the upper pins.

`uo_out` is always driven, because Tiny Tapeout's dedicated outputs have no output enable. For a line that has
to both transmit and receive, such as I2C SDA or a single-wire UART, pin 0 can also be an open-drain pin on
`uio[7]`:

- Set `PINDIRS[0]` (`SET PINDIRS 1`, or `OUT PINDIRS`) to turn it on. Bits 7:1 of PINDIRS have no effect.
- Writing pin 0 = 0 pulls `uio[7]` low. Writing pin 0 = 1 releases it, and an external pull-up takes it high.
  `uio[7]` never drives high.
- While `PINDIRS[0]` is set, reading pin 0 (`WAIT`, `IN PINS`, `MOV ... PINS`) returns the level of the `uio[7]`
  line instead of `ui_in[0]`. The program sees the bus as it really is, including another device pulling it low.
- `uo_out[0]` still shows the value written to pin 0.

All output pins reset high (`0xFF`), on `rst_n` and on a CTRL state machine reset. High is the idle level of UART
TX, SPI `CS_N`, I2C SCL and a released SDA, so nothing looks active before a program runs. Because pin 0 is
already high, setting `PINDIRS[0]` leaves the open-drain line released. If a program clears pin 0 first, set it
high again before setting `PINDIRS[0]`, or the line is pulled low for a cycle.

`ui_in` and `uio[7]` pass through 2-flop synchronizers, so inputs from another clock domain are safe to sample.
The state machine sees every input 2 cycles after it changes: a `WAIT` completes 3 cycles after its pin changes,
and a pin 0 read sees the state machine's own open-drain drive 2 cycles late. The protocol programs' timing
allows for this, including two chips talking to each other, where the delay applies at both ends.

The `uio` pins are an SPI host interface, laid out as a standard SPI Pmod. The host uses it to load the program,
write the TX FIFO, read the RX FIFO, and start or stop the state machine.

### SPI host interface

| Pin      | Direction | Signal |
|----------|-----------|--------|
| `uio[0]` | in  | `CS_N` |
| `uio[1]` | in  | `MOSI` |
| `uio[2]` | out | `MISO` |
| `uio[3]` | in  | `SCK` |
| `uio[4]` | out | `TX_FULL` |
| `uio[5]` | out | `RX_NOT_EMPTY` |
| `uio[6]` | out | `RUNNING` |
| `uio[7]` | in/out | State machine pin 0, open drain (only while `PINDIRS[0]` is set) |

SPI mode 0 (CPOL=0, CPHA=0), MSB first, single device. SCK is sampled on the system clock, so it must be at most
`clk / 8` (about 6 MHz at 50 MHz; 5 MHz is a safe choice).

Each transaction is one `CS_N`-low period. The first byte is a command, `{op[3:0], arg[3:0]}`. While the command
shifts in, `MISO` returns the status byte.

| Command | Name | Following bytes | Effect |
|---------|------|-----------------|--------|
| `0x00` | STATUS | none | Clears the sticky `TX_OVF` and `RX_UDF` flags after reporting them |
| `0x1a` | WRITE_IMEM | `{hi, lo}` per word | Writes words at address `a`, `a+1`, ... (wraps at 32). Allowed while running |
| `0x5a` | WRITE_IMEM | `{hi, lo}` per word | The same, starting at address `16 + a` |
| `0x20` | WRITE_TX | data bytes | Pushes each byte into the TX FIFO. A byte sent while the FIFO is full is dropped and sets `TX_OVF` |
| `0x30` | READ_RX | one dummy byte per byte read | Pops one byte from the RX FIFO per byte clocked out. Reads while empty return `0x00` and set `RX_UDF` |
| `0x4c` | CTRL | none | `c[0]`: running ← `c[0]`. `c[1]`: execute one instruction. `c[2]`: reset the state machine (PC, registers, pins; not the program). `c[3]`: flush both FIFOs |

Unknown commands are ignored until `CS_N` goes high. Every CTRL command writes the run bit, so `0x44` (reset)
also halts. Common CTRL bytes: `0x41` run, `0x40` halt, `0x42` single-step, `0x4C` halt + reset + flush.

Status byte, MSB first: `{RUNNING, TX_FULL, TX_EMPTY, RX_FULL, RX_EMPTY, TX_OVF, RX_UDF, 1}`. Bit 0 is always 1,
so reading `0x00` or `0xFF` means no device is responding. After reset the status is `0x29`.

If `CS_N` rises in the middle of a byte, that partial byte is discarded. In a READ_RX, a byte is popped from the
FIFO as soon as its first bit is clocked out, so aborting partway through a byte loses that byte.

### Protocol programs

[`host/pioemu.py`](../host/pioemu.py) contains six programs, an assembler, and the helpers that frame each
program's FIFO data. It runs unchanged on CPython and MicroPython. Every program runs at one bit per 10 clock
cycles, which is 5 MHz at a 50 MHz clock, and fits in the 32-word instruction memory.

| Program | Words | Outputs | Inputs | Host writes (TX FIFO) | Host reads (RX FIFO) |
|---------|-------|---------|--------|------------------------|----------------------|
| `UART_TX` | 8 | `uo[0]` TX | | Data bytes | |
| `UART_RX` | 9 | | `ui[0]` RX | | Received bytes |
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

## How to test

The design is checked in simulation with cocotb and with formal proofs:

```sh
cd test
make             # instruction set, SPI host interface, reference-model scoreboard
make protocols   # the six protocol programs: against software peers, and chip to chip
make rig         # the DE1-SoC test rig top level, with the testbench playing the ESP32
../formal/run_formal.sh
```

- `test/pio_model.py` is a Python reference model of the state machine. It is checked against the RTL every
  cycle with random programs.
- `test/test_protocols.py` loads each program over SPI. It runs the program against software models of the far
  end, which check the bit timing, and against a second copy of the chip.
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
