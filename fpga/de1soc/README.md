# DE1-SoC test rig

This rig runs the protocol emulator on a Terasic DE1-SoC (Cyclone V) before tapeout. An ESP32 running MicroPython is the host.

The FPGA holds two copies of the design, chips A and B ([../pio_pair.v](../pio_pair.v)), so the two can talk to each other through links inside the FPGA. Chip A's protocol pins also come out on the header, so the ESP32's own UART, I2C and SPI peripherals can act as the other end.

The same top level runs in simulation with `make rig` in [test/](../../test), with the testbench playing the ESP32 ([test/test_de1soc.py](../../test/test_de1soc.py)).

## Build and program

Use Quartus Prime Lite with Cyclone V support:

```sh
cd fpga/de1soc
quartus_sh --flow compile de1soc
quartus_pgm -m jtag -o "p;output_files/de1soc.sof@2"   # the FPGA is device 2 after the HPS
```

`jtagconfig` lists the JTAG chain if `@2` is wrong for your setup.

From WSL with Quartus Prime Lite installed on Windows, [build_wsl.sh](build_wsl.sh) does the same:

```sh
fpga/de1soc/build_wsl.sh            # compile (about 5 minutes); checks timing
fpga/de1soc/build_wsl.sh jtag       # is the board connected?
fpga/de1soc/build_wsl.sh program    # load the bitstream
```

The build uses 2% of the Cyclone V and meets timing on both clocks. The Standard edition of Quartus
needs a license; set `QUARTUS` to point the script at a different install.

The ESP32's USB serial port isn't visible inside WSL by default. Either run `mpremote` from Windows,
or attach the port to WSL from an administrator PowerShell with `usbipd bind --busid <id>` (once)
and `usbipd attach --wsl --busid <id>`. `usbipd list` shows the bus IDs.

## Board controls

| Control | Function |
|---|---|
| `SW[1:0]` | State machine clock: `00` 1 MHz (use this with the ESP32 script), `01` 5 MHz, `10` 12.5 MHz, `11` 25 MHz |
| `SW[2]` | Put both chips on a low-speed USB bus inside the FPGA (chip A host, chip B device). USB needs `SW[1:0]` = `10` or `11` |
| `KEY[0]` | Reset both chips. The rig also resets at power-up and whenever `SW[1:0]` changes |
| `LEDR[7:0]` | Chip A `uo_out` |
| `LEDR[8]` / `LEDR[9]` | Chip A / chip B running |

At 1 MHz, the programs run at 100 kHz: UART at 100 kbaud, SPI SCK and I2C SCL at 100 kHz. The host SPI interface can run at up to 125 kHz, and the script uses 100 kHz.

## Wiring

Every line is 3.3 V. The host is an ESP32-S3 running MicroPython (`ESP32_GENERIC_S3`, the `SPIRAM_OCT`
build for boards with 8 MB of octal PSRAM). Its GPIOs avoid the strapping pins (0, 3, 45, 46), flash and
octal PSRAM (26-37), native USB (19, 20) and the UART0 console (43, 44). To use a classic ESP32, change the
`PIN_*` numbers at the top of [rig_test.py](../../host/esp32/rig_test.py).

| ESP32-S3 GPIO | JP1 pin | `GPIO_0` | Signal | Direction (FPGA) |
|---|---|---|---|---|
| 12 | 1 | 0 | `HOST_SCK` | in |
| 11 | 2 | 1 | `HOST_MOSI` | in |
| 13 | 3 | 2 | `HOST_MISO` | out |
| 10 | 4 | 3 | `HOST_CS_A_N`: selects chip A | in, weak pull-up |
| 9 | 5 | 4 | `HOST_CS_B_N`: selects chip B | in, weak pull-up |
| 4 | 6 | 5 | `LINK0` | in |
| 5 | 7 | 6 | `LINK1` | in |
| 6 | 8 | 7 | `A_UI0`: chip A `ui_in[0]` | in |
| 7 | 9 | 8 | `A_UI1`: chip A `ui_in[1]` | in, weak pull-up |
| 15 | 10 | 9 | `A_UI2`: chip A `ui_in[2]` | in |
| 16 | 13 | 10 | `A_UO0`: chip A `uo_out[0]` | out |
| 17 | 14 | 11 | `A_UO1`: chip A `uo_out[1]`, through a 1 kΩ series resistor | out |
| 18 | 15 | 12 | `A_UO2`: chip A `uo_out[2]` | out |
| 8 | 16 | 13 | `SDA`: open drain, shared by A, B and the ESP32 | in/out |
| GND | 12 or 30 | | Ground | |

JP1 pins 11, 12, 29 and 30 are 5 V, GND, 3.3 V and GND. Don't connect 5 V to anything. Check the header pin numbers against the DE1-SoC user manual before powering up.

**Pull-ups:**
- Fit a 4.7 kΩ pull-up from `SDA` to 3.3 V.
- Fit a 4.7 kΩ pull-up from `A_UI1` to 3.3 V. That line is SCL when the ESP32 is the I2C controller.

The FPGA's weak pull-ups are too weak for 100 kHz I2C.

**Series resistor on `A_UO1`:** `A_UO1` is push-pull, and the ESP32 I2C target may hold SCL low to stretch the clock. The 1 kΩ resistor limits the current when both drive the line at once.

`LINK1:LINK0` selects how the chips are wired ([../pio_pair.v](../pio_pair.v)):

| Link | Connection |
|---|---|
| 0 | None. Chip A's protocol pins are on the header (`A_UI*`, `A_UO*`, `SDA`) |
| 1 | I2C: shared SDA, and chip B's SCL is chip A's `uo[1]` |
| 2 | UART: chip B's RX is chip A's TX (`uo[0]`) |
| 3 | SPI: chip B's MOSI, SCK and CS_N are chip A's `uo[2:0]`, and chip A's MISO is chip B's `uo[0]` |

Signals from the header (`A_UI*`, `SDA`) go straight into the chips, which synchronize their inputs themselves (2 clocks), as the ASIC does. The links inside the FPGA connect directly, the way two chips on a board would.

## Testing over JTAG (no ESP32)

The rig has an In-System Sources and Probes block, `HOST`, which lets the PC take the ESP32's place over the
board's USB-Blaster. [jtag_test.py](jtag_test.py) bit-bangs the SPI host interface through it, selects the
link, and reads both chips' output pins. That covers the tests inside the FPGA, with nothing on the header:

```sh
fpga/de1soc/build_wsl.sh program
fpga/de1soc/jtag_test.py
```

| Test | What it checks |
|---|---|
| `test_reset_state` | Both chips' pins reset high, both are halted, SDA idles high |
| `test_status` | Both chips answer STATUS with `0x29`; only the selected chip runs |
| `test_uart_loopback` | Chip A `UART_TX` → chip B `UART_RX` (link 2) |
| `test_spi_loopback` | Chip A `SPI_CONTROLLER` ↔ chip B `SPI_TARGET` (link 3) |
| `test_i2c_loopback` | Chip A `I2C_CONTROLLER` → chip B `I2C_TARGET`, two transactions with no re-arming (link 1) |
| `test_jmp_pin_upper_imem` | A program in words 20-24 (`WRITE_IMEM 0x5a`) follows chip B's pin 0 with `JMP PIN0` |
| `test_usb_enumeration` | Chip A, as USB host, runs GET_DESCRIPTOR and SET_ADDRESS on chip B, as USB device, over the internal USB bus. Skipped unless `SW[1:0]` is `10` or `11` |
| `test_can_two_chips` | CAN programs ([canpio.py](../../host/canpio.py)) on both chips over the shared SDA line: frames each way, with stuff bits and a remote frame, ACKed by the other chip. 500 kbit/s (10 kbit/s below 12.5 MHz) |
| `test_can_arbitration` | Both chips start a frame at once (10 bit/s, so the JTAG host can line them up): the lower ID wins arbitration and the other chip retries after it |
| `test_usb_and_can_together` | USB in block 0 and CAN in block 1 of both chips at once |
| `test_i2c_long_and_exact_bytes` | I2C writes of 8 bytes (72 bits: a whole number of RX bytes) and 14 bytes, with no stray RX bytes left (link 1) |
| `test_uart_formats` | Chip A to chip B in 7N2, 9N1, 8E1, 7O1, 5N1.5, 9E2, 6M1 and 8S2 (link 2) |
| `test_jtag_two_chips` | Chip A's JTAG controller drives chip B's TAP emulator: IDCODE, IR capture, a DR both ways, a scan through Pause-DR (link 3) |
| `test_swd_two_chips` | Chip A's SWD host and chip B's SWD target: JTAG-to-SWD, line reset, a DP read, an AP write and read (link 1) |
| `test_ps2_two_chips` | Chip A as a PS/2 keyboard, chip B as the host, at a 12.5 kHz clock: scan codes, then ACKed commands (link 1; chip A reads CLK on `A_UI1`, which its pull-up holds high) |
| `test_eth_two_chips` | Manchester-coded Ethernet frames, chip A to chip B: a short frame at clk/20 per bit, a bad FCS, and a 64-byte frame as fast as the JTAG host can stream it (link 2). The full frame skips if the JTAG host is too slow for the clock: use `SW[1:0]` = `00` |

`jtag_test.py name...` runs only the tests whose names contain one of the words given.

The script runs `quartus_stp` as a Tcl shell. A full run takes about 7 seconds at any `SW[1:0]` setting.
The script also connects the USB bus itself (source bit 8), so `SW[2]` can stay off.
While the script is the host (source bit `jtag_en`), the header's SPI, CS and link pins are ignored, and SDA is
resolved inside the FPGA: with nothing on the pad, the FPGA's weak pull-up can't raise it within a bit. When the
script exits, it hands the host back to the header.

## Running the tests

```sh
pip install mpremote
mpremote cp host/pioemu.py host/esp32/pio_host.py :
mpremote run host/esp32/rig_test.py
```

[host/esp32/rig_test.py](../../host/esp32/rig_test.py) prints one line per test:

| Test | What it checks |
|---|---|
| `test_status` | Both chips answer STATUS with `0x29` |
| `test_uart_loopback` | Chip A `UART_TX` sends to chip B `UART_RX` (link 2) |
| `test_spi_loopback` | Chip A `SPI_CONTROLLER` and chip B `SPI_TARGET` exchange data in both directions (link 3) |
| `test_i2c_loopback` | Chip A `I2C_CONTROLLER` writes to chip B `I2C_TARGET` (link 1) |
| `test_uart_tx_to_esp32` | Chip A `UART_TX` sends to the ESP32 UART |
| `test_uart_rx_from_esp32` | The ESP32 UART sends to chip A `UART_RX` |
| `test_i2c_target_from_esp32` | The ESP32 I2C controller writes to chip A `I2C_TARGET`, twice, with no re-arming in between |
| `test_i2c_controller_to_esp32` | Chip A `I2C_CONTROLLER` writes to an ESP32 `machine.I2CTarget`. Skipped if your MicroPython doesn't have one |
| `test_spi_target_from_esp32` | An ESP32 `SoftSPI` controller exchanges data with chip A `SPI_TARGET` |

There's no ESP32 test for `SPI_CONTROLLER`, because MicroPython has no SPI target mode. The SPI loopback covers it instead.

To use a chip from your own script:

```python
from machine import Pin, SPI
import pioemu as P
from pio_host import PioHost

spi = SPI(2, baudrate=100_000, sck=Pin(12), mosi=Pin(11), miso=Pin(13))
a = PioHost(spi, Pin(10))
a.load(P.I2C_CONTROLLER)
acks, data = a.i2c_transaction([0x52 << 1, 0x10], reads=0)
```
