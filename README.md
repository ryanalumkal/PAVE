# PAVE

**Programmable Architecture for Validation and Emulation**

*Emulate. Stress. Observe. Validate.*

[![RTL tests](../../workflows/test/badge.svg)](../../actions/workflows/test.yaml)
[![GDS](../../workflows/gds/badge.svg)](../../actions/workflows/gds.yaml)
[![Documentation](../../workflows/docs/badge.svg)](../../actions/workflows/docs.yaml)
[![FPGA](../../workflows/fpga/badge.svg)](../../actions/workflows/fpga.yaml)

PAVE is an open-source, reprogrammable protocol-emulation ASIC and a platform for automated digital-interface validation. Four independent programmable I/O state machines execute timing-sensitive programs that drive and sample pins, emulate communication endpoints, and exercise hardware under controlled conditions.

Developed for the [Jane Street Protocol Emulator ASIC Competition](https://blog.janestreet.com/protocol-emulator-asic-competition/) using [Tiny Tapeout](https://tinytapeout.com/), PAVE targets the IHP 130 nm process. Inspired by the RP2040 PIO architecture, it extends programmable I/O with configurable protocol primitives and mechanisms useful for verification and validation.

> **Development status:** Pre-tapeout. The default branch contains the baseline design; the [improvements branch](../../tree/improvements) and [PR #3](../../pull/3) contain the next-generation SRAM-based architecture. Proposed validation features and experiments are marked separately below. No fabricated-silicon results or final physical sign-off are claimed.

## Why PAVE?

Conventional peripherals implement a fixed communication protocol in hardware. PAVE instead executes short, reloadable programs, allowing new protocol behavior to be introduced without modifying the RTL.

The goal is not simply to maximize the number of protocols supported, but to make the same hardware useful for three complementary applications:

| Application | Purpose |
| --- | --- |
| Protocol emulation | Generate and receive serial traffic; act as a controller, target, host or device. |
| Interface validation | Exercise a device under test with repeatable traffic, timing variation and controlled fault scenarios. |
| Hardware diagnostics | Observe interface behavior, detect unexpected events, and collect reproducible evidence of failures. |

## Architecture

```mermaid
flowchart TD
    H[External host] -->|SPI: programs, configuration, data| I[Host interface]
    I --> B0
    I --> B1
    subgraph B0[PIO block 0]
      M0[Shared instruction memory] --> S0[State machine 0]
      M0 --> S1[State machine 1]
    end
    subgraph B1[PIO block 1]
      M1[Shared instruction memory] --> S2[State machine 2]
      M1 --> S3[State machine 3]
    end
    S0 <--> G[GPIO mapping and ownership]
    S1 <--> G
    S2 <--> G
    S3 <--> G
    B0 <-.-> E[Global events, barrier and byte channels]
    B1 <-.-> E
    I --> DM[Shared 2 KiB data memory]
    B0 <-.-> DM
    B1 <-.-> DM
    G <-->|Digital protocol signals| D[External device or bus]
```

*Overview of the development architecture. The global event bus, inter-machine byte channels and shared data memory are additions in the improvements branch.*

Each state machine has a compact 16-bit instruction set, 8-bit scratch and shift registers, separate transmit and receive FIFOs, programmable delays and side-set, and control over digital pins. Protocol programs can use configurable CRCs, fractional bit timing and edge resynchronization, line coding and bit stuffing, transactional FIFOs, pattern matching and seeded random generation.

| Feature | Baseline (`main`) | Development (`improvements`, PR #3) |
| --- | --- | --- |
| Execution engines | 4, in two blocks | 4, in two blocks |
| Instruction width | 16 bits | 16 bits |
| Instruction storage | 2 × 128 words (512 bytes total, latch-based ASIC memory) | 2 × 256 words (1 KiB total, dual-port IHP SRAM) |
| Data FIFOs | 16-byte TX and RX per SM | 16-byte TX and RX per SM |
| Data memory | None | 2 KiB shared single-port IHP SRAM: per-SM RX/TX ring buffers behind PUSH/PULL, LOAD/STORE and host access |
| Host interface | SPI | SPI, per-SM EXEC handshake |
| CRC datapath | Configurable CRC | Area-optimized serial CRC, configurable up to 32 bits |
| Coordination | Block-local IRQs | Global event flags, synchronization barrier and four byte channels |
| Arithmetic | Compact PIO operations | 8-bit ALU and conditional skip |
| Extension instructions | None | WAIT with timeout, WAIT EDGE, WAIT ANY, 16-bit timer capture, MATCH, PEEK and hardware WRAP loops |
| Pin control | Configurable GPIO ownership | Additional input mapping and side-set selection |

See the [baseline datasheet](docs/info.md) and [development datasheet](../../blob/improvements/docs/info.md) for the exact ISA, register map, pinout, timing and program examples. The branch checked out determines which features are available.

## Protocol examples

Protocols are implemented using reloadable programs and host-side drivers, not separate fixed-function peripheral controllers.

| Protocol | Example scope | Branch |
| --- | --- | --- |
| UART | Transmit and receive; configurable framing in development | Both |
| SPI | Controller and target examples (mode 0 baseline) | Both |
| I2C | Controller and target transaction examples | Both |
| USB | Low-speed host and device examples | Both |
| CAN | Standard-frame transmission/reception and arbitration examples | Both |
| JTAG | Controller and TAP emulator | Development |
| SWD | Host and target examples | Development |
| PS/2 | Host and device examples | Development |
| Ethernet | Manchester transmit/receive experiments and CRC handling | Development |

These are implemented examples of varying completeness, not claims of certification or full protocol compliance. In particular, Ethernet work is digital Manchester signaling experimentation; full line-rate receive, standard frame buffering and physical 10BASE-T interoperability remain future work. USB and CAN examples cover selected operating modes. Refer to the datasheet and test sources for limits and supported transactions.

## Validation-oriented use cases

PAVE's four independent state machines and the development branch's global coordination primitives provide a foundation for autonomous experiments. A proposed validation configuration assigns distinct roles to the engines:

```mermaid
flowchart LR
    subgraph P[PAVE: example validation configuration]
      T[SM0: traffic generator]
      F[SM1: controlled fault stimulus]
      C[SM2: response checker]
      M[SM3: timing monitor]
      E[Events and byte channels]
      T <--> E
      F <--> E
      C <--> E
      M <--> E
    end
    T --> D[Device under test]
    F -.-> D
    D --> C
    D --> M
    C --> R[Host: results and evidence]
    M --> R
```

This is a **proposed workload**, not an already demonstrated four-engine validation campaign. Signal ownership and electrical constraints must be respected; fault generation is performed through legal, explicitly configured test interfaces rather than conflicting output drivers.

Planned demonstrations include seeded malformed frames, timing-tolerance characterization, transaction recovery, independent monitoring, and replay of minimized failing scenarios. The development branch adds larger data buffering (shared 2 KiB data memory) and stall timeouts; shared trace capture remains a candidate for future silicon revisions, subject to area and timing constraints.

## Verification and hardware validation

PAVE uses multiple complementary verification methods:

- Cocotb RTL regressions for instructions, peripherals, host communication and feature interactions.
- Two-instance protocol simulation and simulation of the DE1-SoC rig.
- Reference-model checking, formal assertions, mutation testing and coverage analysis where supported by the selected revision.
- FPGA validation through JTAG and an independent microcontroller endpoint.
- Tiny Tapeout synthesis, physical design and gate-level tests.

### AVEN — Agentic Verification and Evaluation Network (in development)

AVEN is a standalone, provider-independent framework for AI-assisted hardware verification, FPGA-based validation and eventual post-silicon characterization. PAVE is its first hardware target. The goal is to investigate whether agentic AI can improve the discovery of hardware defects and coverage gaps while preserving independent, reproducible evidence.

```mermaid
flowchart TD
    S[Specifications, RTL and existing tests] --> A[AVEN: agentic analysis and experiment planning]
    A --> T[Targeted tests, assertions and scenarios]
    T --> R[RTL simulation, formal verification and coverage]
    T --> H[DE1-SoC and ESP32 hardware validation]
    R --> E[Independent checks and measured evidence]
    H --> E
    E --> D[Failure reproduction, minimization and review]
    D --> A
    D --> P[Reproducible regression tests and findings]
```

AVEN's proposed workflow coordinates multiple coding agents to interpret specifications, investigate RTL corner cases, generate targeted stimulus and assertions, and select experiments based on coverage and observed behavior. Conventional verification tools execute the tests; independent reference models, scoreboards, formal properties and hardware measurements determine their outcomes. The AI guides the investigation rather than acting as the correctness oracle.

For physical validation, AVEN is intended to automate experiments on PAVE's existing FPGA and microcontroller rig, including seeded protocol faults, timing-tolerance sweeps, response checking and failure replay. Portable scenarios will allow supported black-box tests to be compared across RTL simulation, FPGA prototypes and eventually fabricated silicon.

The research objective is to compare this closed-loop methodology with conventional constrained-random and coverage-guided verification under comparable resource budgets, measuring confirmed defects, coverage, mutation detection, reproducibility and cost.

AVEN is developed separately in a private repository and is not a dependency of PAVE. The public competition deliverables are intended to include reproducible tests, relevant experimental evidence and a description of AI usage, without requiring access to the orchestration framework or paid AI tools.

**Status:** Architecture and methodology are in development. No defect-discovery rate, coverage improvement, autonomous hardware validation results or AI speedup is claimed before experiments are completed.

## FPGA test environment

The [DE1-SoC test rig](fpga/de1soc/README.md) hosts two instances of the design on a Cyclone V FPGA. The instances can communicate through configurable internal links, while external pins allow an ESP32 microcontroller's native peripherals to serve as independent protocol peers.

```mermaid
flowchart LR
    PC[Host workstation] -->|JTAG| FPGA[DE1-SoC: two PAVE instances]
    PC -->|USB serial| MCU[ESP32 test peer]
    MCU -->|SPI host control| FPGA
    FPGA <-->|UART, SPI, I2C and other supported signals| MCU
```

The existing rig supports internal loopback and selected physical protocol tests. Planned automation will add bounded experiment execution, repeatable configuration, result collection and adaptive parameter sweeps. FPGA behavior is not equivalent to fabricated ASIC timing or electrical characterization.

Follow the rig documentation for wiring, voltage, pull-ups, clock selection and supported board configurations before connecting hardware.

## Getting started

Clone the repository. To explore the latest development architecture, select the improvements branch explicitly:

```sh
git clone https://github.com/ryanalumkal/PAVE.git
cd PAVE
git checkout improvements
```

### RTL and protocol simulation

Install Python 3.11+, Make and Icarus Verilog, then install the test dependencies and run the suites:

```sh
python3 -m venv .venv
source .venv/bin/activate
pip install -r test/requirements.txt
cd test
make
make protocols
make rig
```

Inspect the generated JUnit XML results and waveforms for failures; do not rely solely on a Make exit code. The development branch also provides SRAM-macro simulation and alternative datapath build options; see [test/Makefile](test/Makefile) for supported combinations.

### FPGA build and testing

From the repository root, on WSL with Quartus Prime Lite and Cyclone V device support installed on Windows:

```sh
fpga/de1soc/build_wsl.sh
fpga/de1soc/build_wsl.sh jtag
fpga/de1soc/build_wsl.sh program
fpga/de1soc/jtag_test.py
```

See [FPGA setup and wiring](fpga/de1soc/README.md) for prerequisites, clock controls and the ESP32 test procedure.

### ASIC physical design

The development branch targets an 8×4 Tiny Tapeout allocation at a nominal 50 MHz design constraint. The GDS workflow and local hardening scripts provide the physical design flow. The latest local harden of the development branch (three IHP SRAM macros, about 65% utilization) passes LVS and DRC and meets timing at the typical corner (+3.1 ns slack) but not at the slow corner (-5.1 ns); the target frequency is **not** a claim of all-corner timing closure.

Before submission, the project must verify the required competition shuttle/PDK flow, SRAM macro integration, timing across relevant corners, DRC/LVS, Tiny Tapeout precheck and gate-level regressions. See [Actions](../../actions) and the branch-specific configuration for current evidence.

## Repository guide

| Path | Contents |
| --- | --- |
| [src/](src/) | Verilog RTL and physical design configuration |
| [host/](host/) | Python assembler, host interface and protocol programs |
| [test/](test/) | Cocotb regressions and simulation testbenches |
| [fpga/](fpga/) | FPGA wrappers and physical test rig |
| [docs/info.md](docs/info.md) | Detailed architecture, ISA, timing and protocol examples |
| [info.yaml](info.yaml) | Tiny Tapeout project metadata and pinout |

## Roadmap

- [ ] Close timing and pass the competition-required physical design and precheck flow.
- [ ] Strengthen independent reference models, coverage and formal verification of concurrent state-machine behavior.
- [ ] Automate repeatable RTL and FPGA validation campaigns.
- [ ] Demonstrate coordinated traffic generation, fault injection, monitoring and checking.
- [ ] Evaluate external agent-assisted verification against non-AI baselines.
- [x] Add timeout instrumentation and larger data buffering (development branch).
- [ ] Investigate trace capture within the area and timing budget.
- [ ] Document protocol scope, measured results, reproducible regressions, AI usage and known limitations in the competition write-up.

## License and acknowledgements

PAVE is licensed under the [Apache License 2.0](LICENSE). It builds on the Tiny Tapeout Verilog project infrastructure and is inspired by RP2040 programmable I/O.

Developed by Ryan Neil Alumkal for the Jane Street Protocol Emulator ASIC Competition.
