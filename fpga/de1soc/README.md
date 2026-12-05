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
| `KEY[0]` | Reset both chips. The rig also resets at power-up and whenever `SW[1:0]` changes |
| `LEDR[7:0]` | Chip A `uo_out` |
| `LEDR[8]` / `LEDR[9]` | Chip A / chip B running |

At 1 MHz, the programs run at 100 kHz: UART at 100 kbaud, SPI SCK and I2C SCL at 100 kHz. The host SPI interface can run at up to 125 kHz, and the script uses 100 kHz.

## Wiring

Every line is 3.3 V. The ESP32 GPIOs avoid the strapping pins and the flash pins. GPIO 34 is input-only, which is fine because it only carries `A_UO2` into the ESP32.

| ESP32 GPIO | JP1 pin | `GPIO_0` | Signal | Direction (FPGA) |
|---|---|---|---|---|
| 18 | 1 | 0 | `HOST_SCK` | in |
| 23 | 2 | 1 | `HOST_MOSI` | in |
| 19 | 3 | 2 | `HOST_MISO` | out |
| 22 | 4 | 3 | `HOST_CS_A_N`: selects chip A | in, weak pull-up |
| 4 | 5 | 4 | `HOST_CS_B_N`: selects chip B | in, weak pull-up |
| 13 | 6 | 5 | `LINK0` | in |
| 14 | 7 | 6 | `LINK1` | in |
| 25 | 8 | 7 | `A_UI0`: chip A `ui_in[0]` | in |
| 26 | 9 | 8 | `A_UI1`: chip A `ui_in[1]` | in, weak pull-up |
| 33 | 10 | 9 | `A_UI2`: chip A `ui_in[2]` | in |
| 32 | 13 | 10 | `A_UO0`: chip A `uo_out[0]` | out |
| 27 | 14 | 11 | `A_UO1`: chip A `uo_out[1]`, through a 1 kΩ series resistor | out |
| 34 | 15 | 12 | `A_UO2`: chip A `uo_out[2]` | out |
| 21 | 16 | 13 | `SDA`: open drain, shared by A, B and the ESP32 | in/out |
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

spi = SPI(2, baudrate=100_000, sck=Pin(18), mosi=Pin(23), miso=Pin(19))
a = PioHost(spi, Pin(22))
a.load(P.I2C_CONTROLLER)
acks, data = a.i2c_transaction([0x52 << 1, 0x10], reads=0)
```
