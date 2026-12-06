/*
 * Copyright (c) 2026 Ryan Neil Alumkal
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// Two PIO blocks (pio_block), each two PIO-style state machines (pio_sm) with a
// 128-word instruction memory and four IRQ flags, sharing the pins and one SPI
// host interface. State machines 0-1 are block 0, 2-3 block 1.
module tt_um_ryanalumkal (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered, so you can ignore it
    input  wire       clk,      // clock
    input  wire       rst_n     // reset_n - low to reset
);

  // Host side, all from spi_host_if
  wire  [3:0] host_sel;      // SELECT: the state machines host commands go to
  // the one STATUS / READ_RX read: the lowest-numbered selected state machine
  wire  [1:0] rsel = host_sel[0] ? 2'd0 : host_sel[1] ? 2'd1 : host_sel[2] ? 2'd2 :
                     host_sel[3] ? 2'd3 : 2'd0;
  wire        host_cmd, host_data, host_pair;
  wire  [3:0] host_op, host_arg;
  wire  [4:0] host_idx;
  wire  [7:0] host_byte, host_hi;
  wire        host_imem_we;
  wire  [4:0] host_imem_addr;
  wire [15:0] host_imem_wdata;
  wire        host_tx_wr_en, host_rx_rd_en;
  wire  [7:0] host_tx_wdata;
  wire [15:0] host_exec_word;  // EXEC's instruction, one for all four state machines
  wire  [7:0] pincfg;
  // OWNER: physical pin k is driven by state machine {owner_hi[k], owner_lo[k]}
  wire  [7:0] owner_lo, owner_hi;

  // Per state machine (index = state machine number)
  wire  [7:0] out0, out1, out2, out3, oe0, oe1, oe2, oe3;  // physical pins (rotated)
  wire  [3:0] running, tx_full, tx_drained, rx_full, rx_empty;
  wire  [7:0] rx_rdata0, rx_rdata1, rx_rdata2, rx_rdata3;
  wire  [7:0] aux_rdata0, aux_rdata1, aux_rdata2, aux_rdata3;
  wire  [3:0] irq_b0, irq_b1;

  // Physical pins: uo_out, and the pads of pins 0-3
  wire [7:0] pins_out, pins_oe;
  genvar gk;
  generate
    for (gk = 0; gk < 8; gk = gk + 1) begin : pin
      wire [1:0] o = {owner_hi[gk], owner_lo[gk]};
      assign pins_out[gk] = (o == 2'd0) ? out0[gk] : (o == 2'd1) ? out1[gk] :
                            (o == 2'd2) ? out2[gk] : out3[gk];
      assign pins_oe[gk]  = (o == 2'd0) ? oe0[gk]  : (o == 2'd1) ? oe1[gk]  :
                            (o == 2'd2) ? oe2[gk]  : oe3[gk];
    end
  endgenerate

  // Bidirectional pads: physical pins 0-3 can also appear on uio[7:4]
  // (pin 0 = uio[7], pin 1 = uio[6], pin 2 = uio[5], pin 3 = uio[4]).
  // PINCFG (host command 0x80) sets each pad's mode, 2 bits per pin:
  //   0 OFF   the pad keeps its status output (TX_FULL, RX_NOT_EMPTY, RUNNING;
  //           uio[7] is unused); the pin reads ui_in
  //   1 PP    push-pull: drives pins_out while PINDIRS is set, released
  //           otherwise; the pin always reads the pad (half-duplex lines)
  //   2 OD    open drain: pulls low while PINDIRS is set and pins_out is 0;
  //           while PINDIRS is set the pin reads the pad, otherwise ui_in
  //   3 IN    input: the pin reads the pad, which is never driven
  // The default is pin 0 OD (I2C SDA on uio[7]) and pins 1-3 OFF.
  localparam [1:0] PAD_OFF = 2'd0, PAD_PP = 2'd1, PAD_OD = 2'd2, PAD_IN = 2'd3;
  wire [3:0] pad_oe, pad_out, pad_read;
  genvar gp;
  generate
    for (gp = 0; gp < 4; gp = gp + 1) begin : pad
      wire [1:0] mode = pincfg[2*gp+1:2*gp];
      assign pad_oe[gp]   = (mode == PAD_PP) ? pins_oe[gp] :
                            (mode == PAD_OD) ? pins_oe[gp] && !pins_out[gp] : 1'b0;
      assign pad_out[gp]  = (mode == PAD_PP) && pins_oe[gp] && pins_out[gp];
      assign pad_read[gp] = (mode == PAD_PP) || (mode == PAD_IN) ||
                            ((mode == PAD_OD) && pins_oe[gp]);
    end
  endgenerate

  // 2-flop synchronizers on the state machine inputs, which usually come from
  // another clock domain. Inputs reach the state machines 2 cycles late.
  // pad_sync[k] is the pad of physical pin k (uio[7-k]).
  reg  [7:0] ui_meta, ui_sync;
  reg  [3:0] pad_meta, pad_sync;
  wire [3:0] pad_in = {uio_in[4], uio_in[5], uio_in[6], uio_in[7]};
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ui_meta  <= 8'h00;
      ui_sync  <= 8'h00;
      pad_meta <= 4'hF;
      pad_sync <= 4'hF;
    end else begin
      ui_meta  <= ui_in;
      ui_sync  <= ui_meta;
      pad_meta <= pad_in;
      pad_sync <= pad_meta;
    end
  end

  // Physical input pins (WAIT, IN PINS, MOV PINS); each state machine sees them
  // rotated by its pin base
  wire [7:0] sm_in = {ui_sync[7:4],
                      (pad_read & pad_sync) | (~pad_read & ui_sync[3:0])};

  pio_block blk0 (
    .clk(clk), .rst_n(rst_n), .sm_in(sm_in),
    .host_sel(host_sel[1:0]), .host_cmd(host_cmd), .host_data(host_data), .host_op(host_op),
    .host_arg(host_arg), .host_idx(host_idx), .host_byte(host_byte), .host_hi(host_hi),
    .host_pair(host_pair), .host_imem_we(host_imem_we), .host_imem_addr(host_imem_addr),
    .host_imem_wdata(host_imem_wdata),
    .host_tx_wr(host_tx_wr_en), .host_tx_wdata(host_tx_wdata),
    .host_rx_rd({host_rx_rd_en && rsel == 2'd1, host_rx_rd_en && rsel == 2'd0}),
    .host_exec_word(host_exec_word),
    .out0(out0), .out1(out1), .oe0(oe0), .oe1(oe1), .irq(irq_b0),
    .running(running[1:0]), .tx_full(tx_full[1:0]), .tx_drained(tx_drained[1:0]),
    .rx_full(rx_full[1:0]), .rx_empty(rx_empty[1:0]), .rx_rdata0(rx_rdata0), .rx_rdata1(rx_rdata1),
    .aux_rdata0(aux_rdata0), .aux_rdata1(aux_rdata1)
  );

  pio_block blk1 (
    .clk(clk), .rst_n(rst_n), .sm_in(sm_in),
    .host_sel(host_sel[3:2]), .host_cmd(host_cmd), .host_data(host_data), .host_op(host_op),
    .host_arg(host_arg), .host_idx(host_idx), .host_byte(host_byte), .host_hi(host_hi),
    .host_pair(host_pair), .host_imem_we(host_imem_we), .host_imem_addr(host_imem_addr),
    .host_imem_wdata(host_imem_wdata),
    .host_tx_wr(host_tx_wr_en), .host_tx_wdata(host_tx_wdata),
    .host_rx_rd({host_rx_rd_en && rsel == 2'd3, host_rx_rd_en && rsel == 2'd2}),
    .host_exec_word(host_exec_word),
    .out0(out2), .out1(out3), .oe0(oe2), .oe1(oe3), .irq(irq_b1),
    .running(running[3:2]), .tx_full(tx_full[3:2]), .tx_drained(tx_drained[3:2]),
    .rx_full(rx_full[3:2]), .rx_empty(rx_empty[3:2]), .rx_rdata0(rx_rdata2), .rx_rdata1(rx_rdata3),
    .aux_rdata0(aux_rdata2), .aux_rdata1(aux_rdata3)
  );

  // ui_in  = input pins (WAIT, IN, MOV)
  // uo_out = output pins (SET, OUT, MOV)
  //
  // uio = host interface, laid out as a standard SPI Pmod, plus the pads of
  // physical pins 0-3:
  //   uio[0] in  cs_n         uio[4] pin 3 pad, or out tx_full      (USB: device pull-up)
  //   uio[1] in  mosi         uio[5] pin 2 pad, or out rx_not_empty (USB: D-)
  //   uio[2] out miso         uio[6] pin 1 pad, or out running      (USB: D+)
  //   uio[3] in  sck          uio[7] pin 0 pad (open drain by default)
  // The status outputs are SM0's. Low-speed USB (host/usbpio.py) uses the pads of
  // pins 1-3 in push-pull mode.
  wire spi_cs_n = uio_in[0];
  wire spi_mosi = uio_in[1];
  wire spi_sck  = uio_in[3];
  wire spi_miso;

  spi_host_if spi (
    .clk       (clk),
    .rst_n     (rst_n),
    .sck       (spi_sck),
    .cs_n      (spi_cs_n),
    .mosi      (spi_mosi),
    .miso      (spi_miso),
    .running   (running[rsel]),
    .tx_full   (tx_full[rsel]),
    .tx_empty  (tx_drained[rsel]),
    .rx_full   (rx_full[rsel]),
    .rx_empty  (rx_empty[rsel]),
    .rx_rdata  ((rsel == 2'd0) ? rx_rdata0 : (rsel == 2'd1) ? rx_rdata1 :
                (rsel == 2'd2) ? rx_rdata2 : rx_rdata3),
    .aux_rdata ((rsel == 2'd0) ? aux_rdata0 : (rsel == 2'd1) ? aux_rdata1 :
                (rsel == 2'd2) ? aux_rdata2 : aux_rdata3),
    .imem_we   (host_imem_we),
    .imem_addr (host_imem_addr),
    .imem_wdata(host_imem_wdata),
    .tx_wr_en  (host_tx_wr_en),
    .tx_wdata  (host_tx_wdata),
    .exec_word (host_exec_word),
    .rx_rd_en  (host_rx_rd_en),
    .sel       (host_sel),
    .irq       ({irq_b1, irq_b0}),
    .pincfg    (pincfg),
    .owner_lo  (owner_lo),
    .owner_hi  (owner_hi),
    .host_cmd  (host_cmd),
    .host_data (host_data),
    .host_op   (host_op),
    .host_arg  (host_arg),
    .host_idx  (host_idx),
    .host_byte (host_byte),
    .host_hi   (host_hi),
    .host_pair (host_pair)
  );

  assign uo_out  = pins_out;
  // uio[6:4]: the pad (PINCFG not OFF), else SM0's status output
  wire [2:0] pad_on  = {pincfg[3:2] != PAD_OFF, pincfg[5:4] != PAD_OFF, pincfg[7:6] != PAD_OFF};
  wire [2:0] st_out  = {running[0], !rx_empty[0], tx_full[0]};
  wire [2:0] hi_oe   = (pad_on & {pad_oe[1], pad_oe[2], pad_oe[3]}) | ~pad_on;
  wire [2:0] hi_out  = (pad_on & {pad_out[1], pad_out[2], pad_out[3]}) | (~pad_on & st_out);
  assign uio_out = {pad_out[0], hi_out, 1'b0, spi_miso, 2'b00};
  assign uio_oe  = {pad_oe[0], hi_oe, 4'b0100};

  // List all unused inputs to prevent warnings
  wire _unused = &{ena, uio_in[2], 1'b0};

`ifdef FORMAL
  `include "top_props.vh"
`endif

endmodule


// One PIO block: two state machines, their 128-word instruction memory (four
// banks of 32) and four IRQ flags. Each state machine starts in its home bank
// (SMCFG; the first bank 0 and the second bank 1 by default) and can far jump
// into any other (MOV PC / OUT PC), so a program can be up to 128 words, or the
// two state machines can run different programs or share one.
module pio_block (
  input  wire        clk,
  input  wire        rst_n,
  input  wire  [7:0] sm_in,          // physical input pins
  input  wire  [1:0] host_sel,       // SELECT bits of this block's state machines
  input  wire        host_cmd,
  input  wire        host_data,
  input  wire  [3:0] host_op,
  input  wire  [3:0] host_arg,
  input  wire  [4:0] host_idx,
  input  wire  [7:0] host_byte,
  input  wire  [7:0] host_hi,
  input  wire        host_pair,
  input  wire        host_imem_we,
  input  wire  [4:0] host_imem_addr,
  input  wire [15:0] host_imem_wdata,
  input  wire        host_tx_wr,
  input  wire  [7:0] host_tx_wdata,
  input  wire  [1:0] host_rx_rd,     // READ_RX pops this state machine's RX FIFO
  input  wire [15:0] host_exec_word, // EXEC's instruction (spi_host_if)
  output wire  [7:0] out0,           // physical pins (rotated by the pin base)
  output wire  [7:0] out1,
  output wire  [7:0] oe0,
  output wire  [7:0] oe1,
  output reg   [3:0] irq,
  output wire  [1:0] running,
  output wire  [1:0] tx_full,
  output wire  [1:0] tx_drained,
  output wire  [1:0] rx_full,
  output wire  [1:0] rx_empty,
  output wire  [7:0] rx_rdata0,
  output wire  [7:0] rx_rdata1,
  output wire  [7:0] aux_rdata0,     // AUX readback of each state machine
  output wire  [7:0] aux_rdata1
);

  wire  [4:0] pc0, pc1;
  wire  [1:0] bank0, bank1;  // the bank each state machine runs now
  wire  [1:0] home0, home1;  // SMCFG banks: WRITE_IMEM targets
  wire  [2:0] base0, base1;  // pin base: SM pin i is physical pin (i + base) mod 8
  wire  [7:0] smo0, smo1, smoe0, smoe1;  // state machine pins (not rotated)
  wire  [3:0] irq_set0, irq_set1, irq_clr0, irq_clr1;
  wire        tx_empty0, tx_empty1;

  // IMEM write port: no reset, so a program survives rst_n. Writes are allowed
  // while running (like RP2040 PIO). WRITE_IMEM writes the bank of every
  // selected state machine.
  wire  [3:0] imem_bank_we;
  wire  [4:0] imem_addr;
  wire [15:0] imem_wdata;
`ifdef FORMAL
  // Formal: the solver may write any word to any address on any cycle. That is
  // a superset of what the SPI host can do, so properties must hold for ANY
  // program, including one rewritten while running.
  (* anyseq *) reg  [3:0] f_imem_bank_we;
  (* anyseq *) reg  [4:0] f_imem_addr;
  (* anyseq *) reg [15:0] f_imem_wdata;
  assign imem_bank_we = f_imem_bank_we;
  assign imem_addr    = f_imem_addr;
  assign imem_wdata   = f_imem_wdata;
`else
  assign imem_bank_we = {4{host_imem_we}} &
                        (({4{host_sel[0]}} & (4'd1 << home0)) | ({4{host_sel[1]}} & (4'd1 << home1)));
  assign imem_addr    = host_imem_addr;
  assign imem_wdata   = host_imem_wdata;
`endif

`ifdef IMEM_LATCH
  // Latches (half the area of flip-flops, and no hold multiplexer). A word's
  // latch is open for the clock cycle after its write strobe: the strobe goes
  // through one more flip-flop (bank_we_q, glitch-free), and the address and
  // data, which the SPI interface holds until the next write (128+ cycles
  // later), are stable from before the latch opens until after it closes.
  reg [3:0] bank_we_q;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) bank_we_q <= 4'd0;
    else        bank_we_q <= imem_bank_we;
  end
  wire [16*128-1:0] imem_flat;
  genvar gw;
  generate
    for (gw = 0; gw < 128; gw = gw + 1) begin : word
      wire       open = bank_we_q[gw / 32] && (imem_addr == gw % 32);
      reg [15:0] q;
      /* verilator lint_off LATCH */
      always @(*) if (open) q = imem_wdata;
      /* verilator lint_on LATCH */
      assign imem_flat[16*gw +: 16] = q;
    end
  endgenerate
  wire [15:0] instr0 = imem_flat[16*{bank0, pc0} +: 16];
  wire [15:0] instr1 = imem_flat[16*{bank1, pc1} +: 16];
`else
  // Flip-flops (formal, FPGA and the RTL testbench)
  reg  [15:0] instruction_memory [0:127];
  always @(posedge clk) begin
    if (imem_bank_we[0]) instruction_memory[{2'd0, imem_addr}] <= imem_wdata;
    if (imem_bank_we[1]) instruction_memory[{2'd1, imem_addr}] <= imem_wdata;
    if (imem_bank_we[2]) instruction_memory[{2'd2, imem_addr}] <= imem_wdata;
    if (imem_bank_we[3]) instruction_memory[{2'd3, imem_addr}] <= imem_wdata;
  end
  wire [15:0] instr0 = instruction_memory[{bank0, pc0}];
  wire [15:0] instr1 = instruction_memory[{bank1, pc1}];
`endif

  // Pin mapping. Each state machine has 8 pins, rotated by its pin base onto
  // the 8 physical pins, so a program written for pins 0-1 runs on pins 4-5
  // with base 4. OWNER (top level) picks which state machine drives each
  // physical pin; all of them read every pin.
  function [7:0] rotl(input [7:0] v, input [2:0] b);  // SM pin i -> physical (i + b)
    reg [15:0] t;
    begin
      t    = {v, v} << b;
      rotl = t[15:8];
    end
  endfunction
  function [7:0] rotr(input [7:0] v, input [2:0] b);  // physical (i + b) -> SM pin i
    reg [15:0] t;
    begin
      t    = {v, v} >> b;
      rotr = t[7:0];
    end
  endfunction
  assign out0 = rotl(smo0, base0);
  assign out1 = rotl(smo1, base1);
  assign oe0  = rotl(smoe0, base0);
  assign oe1  = rotl(smoe1, base1);

  // CRC setup, shared by the block's two state machines (each keeps its own CRC
  // register, feed and setup A/B choice). CRC writes from the host go here when
  // SELECT includes either of them. No reset: the host writes a setup before a
  // program uses it.
  localparam [3:0] CMD_CRC = 4'hA;
  reg  [31:0] crc_poly, crc_init, crc_check;        // setup A, left-aligned
  reg  [15:0] crc_poly_b, crc_init_b, crc_check_b;  // setup B: the top 16 bits
  wire        crc_wr = host_data && (host_sel != 2'b00) && (host_op == CMD_CRC) &&
                       (host_idx < 5'd4);
  // CRC setup A (arg 0-2): 4 bytes; setup B (arg 4-6): the first 2 of them
  always @(posedge clk) begin
    if (crc_wr) case (host_arg[2:0])
      3'd0: crc_poly  <= {crc_poly[23:0], host_byte};
      3'd1: crc_init  <= {crc_init[23:0], host_byte};
      3'd2: crc_check <= {crc_check[23:0], host_byte};
      3'd4: if (host_idx < 5'd2) crc_poly_b  <= {crc_poly_b[7:0], host_byte};
      3'd5: if (host_idx < 5'd2) crc_init_b  <= {crc_init_b[7:0], host_byte};
      3'd6: if (host_idx < 5'd2) crc_check_b <= {crc_check_b[7:0], host_byte};
      default: ;
    endcase
  end

  // IRQ flags, shared by the block's state machines: IRQ sets or clears one,
  // WAIT IRQ waits for one. A set wins over a clear in the same cycle.
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) irq <= 4'd0;
    else        irq <= (irq & ~(irq_clr0 | irq_clr1)) | irq_set0 | irq_set1;
  end

  pio_sm #(.BANK_RESET(2'd0)) sm0 (
    .clk(clk), .rst_n(rst_n), .instr(instr0), .pc(pc0), .bank(bank0), .home_bank(home0), .base(base0),
    .sm_in(rotr(sm_in, base0)), .pins_out(smo0), .pins_oe(smoe0),
    .irq(irq), .irq_set(irq_set0), .irq_clr(irq_clr0),
    .host_en(host_sel[0]), .host_cmd(host_cmd), .host_data(host_data), .host_op(host_op),
    .host_arg(host_arg), .host_idx(host_idx), .host_byte(host_byte), .host_hi(host_hi),
    .host_pair(host_pair),
    .host_tx_wr(host_tx_wr && host_sel[0]), .host_tx_wdata(host_tx_wdata),
    .host_rx_rd(host_rx_rd[0]), .exec_word(host_exec_word),
    .crc_poly(crc_poly), .crc_init(crc_init), .crc_check(crc_check),
    .crc_poly_b(crc_poly_b), .crc_init_b(crc_init_b), .crc_check_b(crc_check_b),
    .running(running[0]), .tx_full(tx_full[0]), .tx_empty(tx_empty0), .tx_drained(tx_drained[0]),
    .rx_full(rx_full[0]), .rx_empty(rx_empty[0]), .rx_rdata(rx_rdata0),
    .aux_rdata(aux_rdata0)
  );

  pio_sm #(.BANK_RESET(2'd1)) sm1 (
    .clk(clk), .rst_n(rst_n), .instr(instr1), .pc(pc1), .bank(bank1), .home_bank(home1), .base(base1),
    .sm_in(rotr(sm_in, base1)), .pins_out(smo1), .pins_oe(smoe1),
    .irq(irq), .irq_set(irq_set1), .irq_clr(irq_clr1),
    .host_en(host_sel[1]), .host_cmd(host_cmd), .host_data(host_data), .host_op(host_op),
    .host_arg(host_arg), .host_idx(host_idx), .host_byte(host_byte), .host_hi(host_hi),
    .host_pair(host_pair),
    .host_tx_wr(host_tx_wr && host_sel[1]), .host_tx_wdata(host_tx_wdata),
    .host_rx_rd(host_rx_rd[1]), .exec_word(host_exec_word),
    .crc_poly(crc_poly), .crc_init(crc_init), .crc_check(crc_check),
    .crc_poly_b(crc_poly_b), .crc_init_b(crc_init_b), .crc_check_b(crc_check_b),
    .running(running[1]), .tx_full(tx_full[1]), .tx_empty(tx_empty1), .tx_drained(tx_drained[1]),
    .rx_full(rx_full[1]), .rx_empty(rx_empty[1]), .rx_rdata(rx_rdata1),
    .aux_rdata(aux_rdata1)
  );

  wire _unused_blk = &{tx_empty0, tx_empty1, 1'b0};

`ifdef FORMAL
  `include "block_props.vh"
`endif

endmodule


// One PIO-style state machine: the instruction decoder and executor, its
// FIFOs, bit clock, line coder and CRC unit, and its host registers. The
// instruction memory, pins and IRQ flags live in the top level.
module pio_sm #(
  parameter [1:0] BANK_RESET = 2'd0  // the IMEM bank this state machine runs after reset
) (
  input  wire        clk,
  input  wire        rst_n,
  input  wire [15:0] instr,     // IMEM word at {bank, pc}
  output reg   [4:0] pc,
  output reg   [1:0] bank,      // the IMEM bank running now (far jumps change it)
  output reg   [1:0] home_bank, // SMCFG bank: where WRITE_IMEM writes, and reset starts
  output reg   [2:0] base,      // pin base (the top level rotates the pins by it)
  input  wire  [7:0] sm_in,     // input pins, already rotated by base
  output reg   [7:0] pins_out,
  output reg   [7:0] pins_oe,   // PINDIRS
  input  wire  [3:0] irq,       // shared IRQ flags
  output wire  [3:0] irq_set,
  output wire  [3:0] irq_clr,
  // Host bus from spi_host_if: host_cmd pulses with a command byte (host_op,
  // host_arg from it), host_data with each following byte (host_idx counts
  // them; with host_pair set it is the low byte of {host_hi, host_byte}).
  // host_en: SELECT includes this state machine.
  input  wire        host_en,
  input  wire        host_cmd,
  input  wire        host_data,
  input  wire  [3:0] host_op,
  input  wire  [3:0] host_arg,
  input  wire  [4:0] host_idx,
  input  wire  [7:0] host_byte,
  input  wire  [7:0] host_hi,
  input  wire        host_pair,
  input  wire        host_tx_wr,
  input  wire  [7:0] host_tx_wdata,
  input  wire        host_rx_rd,
  input  wire [15:0] exec_word,  // EXEC: the host's instruction (shared, in spi_host_if)
  // CRC setup, shared by the block's state machines (in pio_block)
  input  wire [31:0] crc_poly,     // setup A, left-aligned
  input  wire [31:0] crc_init,
  input  wire [31:0] crc_check,
  input  wire [15:0] crc_poly_b,   // setup B: the top 16 bits
  input  wire [15:0] crc_init_b,
  input  wire [15:0] crc_check_b,
  output reg         running,
  output wire        tx_full,
  output wire        tx_empty,   // nothing left to PULL
  output wire        tx_drained, // nothing unread or held (TX_EMPTY in the host's STATUS)
  output wire        rx_full,
  output wire        rx_empty,
  output wire  [7:0] rx_rdata,
  output wire  [7:0] aux_rdata  // AUX readback: matcher {mt_seen, mt_hits}
);

  reg [7:0] osr;
  reg [7:0] isr;
  reg [7:0] x;
  reg [7:0] y;
  reg [3:0] osr_count;
  wire      osr_empty = (osr_count == 0);
  reg [3:0] isr_count;
  wire      isr_full  = (isr_count == 4'd8);

  // Pins reset high: the idle level of UART TX, SPI CS_N, I2C SCL and a
  // released open-drain SDA. Applied on rst_n and on a CTRL soft reset.
  localparam [7:0] PINS_RESET = 8'hFF;

  // Host registers (see spi_host_if for the commands). running is a level set
  // by CTRL; the SM executes while it is high, or for one cycle on a step pulse.
  localparam [3:0] CMD_CTRL = 4'h4, CMD_CLKDIV = 4'h6, CMD_AUX = 4'h7, CMD_BITCLK = 4'h9,
                   CMD_CRC = 4'hA, CMD_LINECFG = 4'hB, CMD_SMCFG = 4'hC,
                   CMD_EXEC = 4'hF;
  reg         sm_step;
  reg         sm_rst;
  reg         fifo_clr;
  reg  [15:0] clkdiv;  // execute one instruction every clkdiv + 1 clocks
  reg  [15:0] bitdiv;  // bit clock period, in quarter state machine cycles
  reg   [3:0] bitcfg;  // {resync enable, resync pin[2:0]}
  reg  [11:0] linecfg;  // line coder setup (LINECFG)
  reg         txn;      // SMCFG[4]: FIFO transactions (SET FIFO)
  // AUX (0x7s): random source, jitter, timer and matcher setup (see below)
  reg   [7:0] rand_mask;  // 0x71: IN RAND reads lfsr[7:0] & rand_mask
  reg   [2:0] jit_mask;   // 0x72: extra delay lfsr[10:8] & jit_mask after each instruction
  reg   [2:0] tmr_pre;    // 0x73: the timer counts once every 2^tmr_pre cycles
  reg   [3:0] mt_cfg;     // 0x74: {halt on trip, IRQ on trip, IRQ flag[1:0]}
  // 0x78-0x7B: rule r's value, mask and {enable, -, trip, chain, pos}, 8 or 7
  // bits per rule (rule r at bits 8r / 7r)
  reg  [31:0] mt_val, mt_mask;
  reg  [27:0] mt_rcfg;  // {enable, trip, chain, pos[3:0]} per rule
  wire        mt_halt;        // a rule tripped with halt on: stop running

  wire hcmd  = host_en && host_cmd;
  wire hdata = host_en && host_data;
  wire haux  = hdata && (host_op == CMD_AUX);
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      running   <= 1'b0;
      sm_step   <= 1'b0;
      sm_rst    <= 1'b0;
      fifo_clr  <= 1'b0;
      clkdiv    <= 16'd0;
      bitdiv    <= 16'd40;  // 10 cycles per bit, like the protocol programs
      bitcfg    <= 4'd0;
      linecfg   <= 12'd0;
      home_bank <= BANK_RESET;
      base      <= 3'd0;
      txn       <= 1'b0;
      rand_mask <= 8'hFF;
      jit_mask  <= 3'd0;
      tmr_pre   <= 3'd0;
      mt_cfg    <= 4'd0;
      mt_val    <= 32'd0;
      mt_mask   <= 32'd0;
      mt_rcfg   <= 28'd0;
    end else begin
      // CTRL strobes are one-shot
      sm_step  <= 1'b0;
      sm_rst   <= 1'b0;
      fifo_clr <= 1'b0;
      if (mt_halt) running <= 1'b0;  // (a CTRL in the same cycle wins)
      if (haux && host_idx == 5'd0) case (host_arg)
        4'd1: rand_mask <= host_byte;
        4'd2: jit_mask  <= host_byte[2:0];
        4'd3: tmr_pre   <= host_byte[2:0];
        4'd4: mt_cfg    <= host_byte[3:0];
        default: ;
      endcase
      if (haux && host_arg[3]) case (host_idx)
        5'd0: mt_val[8*host_arg[1:0] +: 8]  <= host_byte;
        5'd1: mt_mask[8*host_arg[1:0] +: 8] <= host_byte;
        5'd2: mt_rcfg[7*host_arg[1:0] +: 7] <= {host_byte[7], host_byte[5:0]};
        default: ;
      endcase
      if (hcmd) case (host_op)
        CMD_CTRL: begin
          running  <= host_arg[0];
          sm_step  <= host_arg[1];
          sm_rst   <= host_arg[2];
          fifo_clr <= host_arg[3];
        end
        CMD_BITCLK: bitcfg <= host_arg;
        default: ;
      endcase
      if (hdata) case (host_op)
        CMD_CLKDIV: if (host_pair) clkdiv <= {host_hi, host_byte};  // later pairs overwrite
        CMD_BITCLK: if (host_pair) bitdiv <= {host_hi, host_byte};
        CMD_LINECFG: begin
          if (host_idx == 5'd0) linecfg[7:0]  <= host_byte;
          if (host_idx == 5'd1) linecfg[11:8] <= host_byte[3:0];
        end
        CMD_SMCFG: if (host_idx == 5'd0) begin
          base      <= host_byte[2:0];
          home_bank <= host_byte[4:3];
          txn       <= host_byte[5];
        end
        default: ;  // CRC: pio_block; EXEC: spi_host_if holds the word; AUX: above
      endcase
    end
  end

  // Clock divider: a running SM issues on a tick, once every clkdiv + 1
  // clocks; a CTRL step executes at once. ">=" so lowering clkdiv while
  // running can't leave the counter stranded above it.
  reg  [15:0] div_cnt;
  wire        sm_tick = (div_cnt >= clkdiv);
  wire        sm_exec = (running && sm_tick) || sm_step;

  // EXEC: the host's instruction runs in place of the next one fetched, once,
  // even while the state machine is halted. It doesn't advance the PC.
  wire        host_exec = hdata && (host_op == CMD_EXEC) && host_pair;
  wire        host_bank = hdata && (host_op == CMD_SMCFG) && (host_idx == 5'd0);
  reg         exec_pending;

  // Current instruction
  wire [15:0] instr_reg = exec_pending ? exec_word : instr;

  // Common fields
  wire [2:0] opcode         = instr_reg[15:13];
  // [12:8] delay/side-set: [12] side-set enable, [11] side-set value for
  // pin 1 (uo_out[1]), [10:8] delay cycles after the instruction completes
  wire       side_en        = instr_reg[12];
  wire       side_val       = instr_reg[11];
  wire [2:0] delay          = instr_reg[10:8];

  // Overlapping lower-byte fields (bits 7:0)
  wire [2:0] condition = instr_reg[7:5];   // JMP
  wire [2:0] src_high  = instr_reg[7:5];   // IN
  wire [2:0] dest      = instr_reg[7:5];   // OUT, MOV, SET

  wire [4:0] address   = instr_reg[4:0];   // JMP
  wire [4:0] index     = instr_reg[4:0];   // WAIT, IRQ
  wire [4:0] bit_count = instr_reg[4:0];   // IN, OUT
  wire [4:0] set_data  = instr_reg[4:0];   // SET

  // Instruction-specific flags
  wire       wait_pol = instr_reg[7];
  wire [1:0] wait_src = instr_reg[6:5];

  wire       push_pull_dir = instr_reg[7];  // 0 = PUSH, 1 = PULL
  wire       flag_6        = instr_reg[6];  // IfF (PUSH), IfE (PULL), Clr (IRQ)
  wire       flag_5        = instr_reg[5];  // Blk (PUSH/PULL), Wait (IRQ)

  wire [1:0] mov_op  = instr_reg[4:3];
  wire [2:0] mov_src = instr_reg[2:0];

  // IN/OUT shift amount: 0 or anything > 8 means a full 8 bits
  wire [3:0] in_count = (bit_count == 0 || bit_count > 8) ? 4'd8 : bit_count[3:0];
  wire [7:0] in_mask  = 8'hFF >> (4'd8 - in_count);


  // 16-entry FIFOs: room for a whole low-speed USB packet
  localparam FIFO_AW = 4;
  // The TX FIFO stores in latches in the ASIC (IMEM_LATCH): its only writer is
  // the SPI host, which holds tx_wdata for 64+ clocks after each write.
`ifdef IMEM_LATCH
  localparam TX_LATCH = 1;
`else
  localparam TX_LATCH = 0;
`endif

  // TX FIFO: host (SPI) writes, SM (PULL) reads into OSR
  // RX FIFO: SM (PUSH) writes from ISR, host (SPI) reads
  wire [7:0] tx_rdata;

  // Delay counter: while nonzero the SM idles (counting down) instead of
  // fetching. An instruction issues when the SM runs and no delay is pending.
  reg  [3:0] delay_cnt;  // delay (0-7) plus jitter (0-7)
  wire       issue = (sm_exec || exec_pending) && !sm_rst && (delay_cnt == 4'd0);
  // PC after an instruction that doesn't jump (an EXEC leaves it alone)
  wire [4:0] pc_inc = exec_pending ? pc : pc + 5'd1;

  // SET OSR, imm8 (SET destination 7) and SET FIFO, v (destination 6):
  //   v[0] RX commit  v[1] RX discard  v[2] TX commit  v[3] TX rewind
  //   v[4] TX flush: drop everything queued (transactions on or off)
  // (with transactions on, SMCFG[4]; see module fifo)
  wire set_osr  = (opcode == 3'b111) && (dest == 3'b111);
  wire set_fifo = issue && (opcode == 3'b111) && (dest == 3'b110);

  // SM FIFO side-effects are combinational so the FIFO updates on the same edge
  wire pull_do = issue && (opcode == 3'b100) && push_pull_dir
                 && !(flag_6 && !osr_empty) && !tx_empty;
  wire push_do = issue && (opcode == 3'b100) && !push_pull_dir
                 && !(flag_6 && !isr_full) && !rx_full;

  wire       tx_wr_en = host_tx_wr;
  wire [7:0] tx_wdata = host_tx_wdata;
  wire       tx_rd_en = pull_do;
  wire       rx_wr_en = push_do;
  wire [7:0] rx_wdata = isr;
  wire       rx_rd_en = host_rx_rd;

  fifo #(.DATA_WIDTH(8), .ADDR_WIDTH(FIFO_AW), .LATCH(TX_LATCH)) tx_fifo (
    .clk     (clk),
    .rst_n   (rst_n),
    .clr     (fifo_clr),
    .wr_en   (tx_wr_en),
    .rd_en   (tx_rd_en),
    .data_in (tx_wdata),
    .data_out(tx_rdata),
    .full    (tx_full),
    .empty   (tx_empty),
    .drained (tx_drained),
    .rd_hold   (txn),
    .rd_commit (set_fifo && set_data[2]),
    .rd_rewind (set_fifo && set_data[3]),
    .rd_flush  (set_fifo && set_data[4]),
    .wr_hold   (1'b0),
    .wr_commit (1'b0),
    .wr_discard(1'b0)
  );

  fifo #(.DATA_WIDTH(8), .ADDR_WIDTH(FIFO_AW)) rx_fifo (
    .clk     (clk),
    .rst_n   (rst_n),
    .clr     (fifo_clr),
    .wr_en   (rx_wr_en),
    .rd_en   (rx_rd_en),
    .data_in (rx_wdata),
    .data_out(rx_rdata),
    .full    (rx_full),
    .empty   (rx_empty),
    .drained (),
    .rd_hold   (1'b0),
    .rd_commit (1'b0),
    .rd_rewind (1'b0),
    .rd_flush  (1'b0),
    .wr_hold   (txn),
    .wr_commit (set_fifo && set_data[0]),
    .wr_discard(set_fifo && set_data[1])
  );

  // Bit clock (clock recovery). A phase accumulator that advances 4 per state
  // machine cycle (sm_exec) and strobes each time it passes bitdiv, so one bit
  // is bitdiv / 4 cycles, fractions included. With bitcfg[3] set, every
  // transition of pin bitcfg[2:0] re-aligns it so the next strobe falls half a
  // bit later: in the middle of the bit that just started. A strobe is held
  // (bc_pending) until a WAIT 1 BIT consumes it. WAIT 0 BIT re-aligns the clock
  // by hand and drops any held strobe; it never stalls.
  localparam [1:0] WAIT_GPIO = 2'd0, WAIT_BIT = 2'd1;
  reg  [15:0] bc_phase;
  reg         bc_pending, bc_last;
  wire [16:0] bc_next    = {1'b0, bc_phase} + 17'd4;
  wire        bc_strobe  = bc_next >= {1'b0, bitdiv};
  wire        bc_pin     = sm_in[bitcfg[2:0]];
  wire        bc_edge    = bitcfg[3] && !lc_tx && (bc_pin != bc_last);
  wire        wait_bit   = (opcode == 3'b001) && (wait_src == WAIT_BIT);
  // SET LINE with its restart bit re-aligns the bit clock too
  wire        line_restart = issue && (opcode == 3'b111) && (dest == 3'b101) && set_data[2];
  wire        bc_realign = (issue && wait_bit && !wait_pol) || line_restart;
  wire        bc_consume = issue && wait_bit && wait_pol && bc_pending;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      bc_phase   <= 16'd0;
      bc_pending <= 1'b0;
      bc_last    <= 1'b0;
    end else if (sm_rst) begin
      bc_phase   <= 16'd0;
      bc_pending <= 1'b0;
      bc_last    <= 1'b0;
    end else begin
      // time advances on state machine cycles; a realign or consume applies
      // whenever its instruction issues (an EXEC included)
      if (sm_exec) bc_last <= bc_pin;
      if (bc_realign || (sm_exec && bc_edge)) bc_phase <= {1'b0, bitdiv[15:1]};
      else if (sm_exec && bc_strobe)          bc_phase <= bc_next[15:0] - bitdiv;
      else if (sm_exec)                       bc_phase <= bc_next[15:0];
      if (bc_realign)                                bc_pending <= 1'b0;
      else if (sm_exec && bc_strobe && !lc_suppress) bc_pending <= 1'b1;
      else if (bc_consume)                           bc_pending <= 1'b0;
    end
  end

  // Line coder: NRZI and bit stuffing on one pin, between the shift registers
  // and the line, run off the bit clock. LINECFG (host) holds the protocol's
  // fixed parameters:
  //   [2:0] coded pin  [3] diff: pin+1 carries the complement (D+/D-)
  //   [4] NRZI (a 0 is a transition)  [5] idle line level  [6] bit stuffing
  //   [10:8] stuff run length N  [11] 1: stuff after N ones (USB, HDLC);
  //          0: after N equal bits of either value (CAN)
  // SET LINE, v (SET destination 5): v[0] receive, v[1] transmit, v[2] restart
  // (line level = idle, runs and the stuffing error cleared).
  // Receive: at each bit clock strobe the coded pin is sampled and decoded;
  // IN PINS then reads that data bit in place of the pin. Transmit: OUT PINS
  // encodes osr[0] onto the coded pin (and its complement). A stuffed bit,
  // in either direction, takes a strobe of its own that the program never
  // sees, so WAIT 1 BIT simply lasts a bit longer. A received stuffed bit of
  // the wrong value sets a stuffing error, which also makes CRC_OK read 0.
  // While transmitting, the bit clock does not re-align on edges.
  wire  [2:0] lc_pin   = linecfg[2:0];
  wire        lc_diff  = linecfg[3];
  wire        lc_nrzi  = linecfg[4];
  wire        lc_idle  = linecfg[5];
  wire        lc_stuff = linecfg[6];
  wire  [2:0] lc_n     = linecfg[10:8];
  wire        lc_ones  = linecfg[11];
  reg         lc_rx, lc_tx;
  reg         lc_tx_lvl, lc_tx_last, lc_rx_prev, lc_rx_last, lc_rx_bit, lc_err;
  reg   [2:0] lc_tx_run, lc_rx_run;

  wire        set_line    = issue && (opcode == 3'b111) && (dest == 3'b101);
  wire        lc_strobe   = sm_exec && bc_strobe && !bc_realign;
  wire        lc_rx_lvl   = sm_in[lc_pin];
  wire        lc_rx_d     = lc_nrzi ? (lc_rx_lvl == lc_rx_prev) : lc_rx_lvl;
  wire        lc_rx_stuff = lc_rx && lc_stuff && (lc_rx_run == lc_n);
  wire        lc_tx_stuff = lc_tx && lc_stuff && (lc_tx_run == lc_n);
  wire        lc_suppress = lc_strobe && (lc_rx_stuff || lc_tx_stuff);
  // stuffed bit value: 0 after ones, else the complement of the run
  wire        lc_tx_sbit  = lc_ones ? 1'b0 : !lc_tx_last;
  wire        lc_rx_sbit  = lc_ones ? 1'b0 : !lc_rx_last;
  // a transmitted data bit (OUT PINS while transmitting)
  wire        lc_out      = issue && (opcode == 3'b011) && (dest == 3'b000) && lc_tx;
  wire        lc_tx_bit   = lc_out ? osr[0] : lc_tx_sbit;
  wire        lc_tx_new   = lc_nrzi ? (lc_tx_bit ? lc_tx_lvl : !lc_tx_lvl) : lc_tx_bit;
  wire        lc_tx_drive = lc_out || (lc_strobe && lc_tx_stuff);

  // next run length after bit d
  function [2:0] lc_run_next(input ones, input [2:0] run, input last, input d);
    if (ones) lc_run_next = d ? ((run == 3'd7) ? 3'd7 : run + 3'd1) : 3'd0;
    else      lc_run_next = (d == last) ? ((run == 3'd7) ? 3'd7 : run + 3'd1) : 3'd1;
  endfunction

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      lc_rx <= 1'b0; lc_tx <= 1'b0;
      lc_tx_lvl <= 1'b0; lc_tx_last <= 1'b0; lc_rx_prev <= 1'b0; lc_rx_last <= 1'b0;
      lc_rx_bit <= 1'b0; lc_err <= 1'b0; lc_tx_run <= 3'd0; lc_rx_run <= 3'd0;
    end else if (sm_rst) begin
      lc_rx <= 1'b0; lc_tx <= 1'b0;
      lc_tx_lvl <= 1'b0; lc_tx_last <= 1'b0; lc_rx_prev <= 1'b0; lc_rx_last <= 1'b0;
      lc_rx_bit <= 1'b0; lc_err <= 1'b0; lc_tx_run <= 3'd0; lc_rx_run <= 3'd0;
    end else if (set_line) begin
      lc_rx <= set_data[0];
      lc_tx <= set_data[1];
      if (set_data[2]) begin
        lc_tx_lvl  <= lc_idle;
        lc_rx_prev <= lc_idle;
        lc_tx_run  <= 3'd0;
        lc_rx_run  <= 3'd0;
        lc_err     <= 1'b0;
      end
    end else begin
      // receive: one bit per strobe
      if (lc_strobe && lc_rx) begin
        lc_rx_prev <= lc_rx_lvl;
        if (lc_rx_stuff) begin
          if (lc_rx_d != lc_rx_sbit) lc_err <= 1'b1;
          lc_rx_run  <= lc_run_next(lc_ones, 3'd0, lc_rx_sbit, lc_rx_sbit);
          lc_rx_last <= lc_rx_sbit;
        end else begin
          lc_rx_bit  <= lc_rx_d;
          lc_rx_run  <= lc_run_next(lc_ones, lc_rx_run, lc_rx_last, lc_rx_d);
          lc_rx_last <= lc_rx_d;
        end
      end
      // transmit: a data bit (OUT PINS) or a stuffed bit (strobe)
      if (lc_tx_drive) begin
        lc_tx_lvl  <= lc_tx_new;
        lc_tx_last <= lc_tx_bit;
        lc_tx_run  <= lc_out ? lc_run_next(lc_ones, lc_tx_run, lc_tx_last, lc_tx_bit)
                             : lc_run_next(lc_ones, 3'd0, lc_tx_sbit, lc_tx_sbit);
      end
    end
  end

  // While receiving, IN PINS, JMP PIN and the CRC's IN bits read the decoded
  // bit in place of the coded pin. On a differential line the complement pin
  // reads 1 while both pins are equal (USB SE0 or SE1: an end of packet).
  wire  [7:0] lc_pin_mask  = 8'd1 << lc_pin;
  wire  [7:0] lc_diff_mask = lc_diff ? (8'd1 << (lc_pin + 3'd1)) : 8'd0;
  wire        lc_pair_bad  = sm_in[lc_pin] == sm_in[lc_pin + 3'd1];
  wire  [7:0] in_pins      = lc_rx ? ((sm_in & ~lc_pin_mask & ~lc_diff_mask) |
                                      ({8{lc_rx_bit}} & lc_pin_mask) |
                                      ({8{lc_pair_bad}} & lc_diff_mask))
                                   : sm_in;
  // OUT PINS while transmitting writes the coded pin (and its complement) only
  wire  [7:0] lc_pins_out  = (pins_out & ~lc_pin_mask & ~lc_diff_mask) |
                             ({8{lc_tx_new}} & lc_pin_mask) | ({8{!lc_tx_new}} & lc_diff_mask);

  // CRC unit. A 32-bit Galois CRC register, MSB-aligned so any width up to 32
  // works: the host loads the polynomial, start value and check value shifted
  // up to bit 31. While enabled it takes every bit an OUT PINS shifts out
  // (LSB first, wire order) and every bit an IN PINS shifts in (in arrival
  // order: the highest of the n bits first). SET CRC, v (SET destination 3):
  //   v[0] restart from crc_init   v[1] take OUT PINS bits   v[2] take IN PINS bits
  //   v[3] shift the CRC left 8, so MOV ..., CRC reads the next byte
  //   v[4] with v[0]: restart with setup B (16 bits wide at most) instead of A
  // MOV source 4 (CRC_OK) is 1 when the CRC equals the check value, else 0. MOV
  // source 5 (CRC) is its top byte, crc[31:24].
  reg  [31:0] crc;
  reg   [1:0] crc_feed;  // {IN, OUT}
  reg         crc_sel;   // setup B in use
  wire [31:0] crc_poly_n  = crc_sel ? {crc_poly_b, 16'd0}  : crc_poly;
  wire [31:0] crc_check_n = crc_sel ? {crc_check_b, 16'd0} : crc_check;
  wire        crc_ok    = (crc == crc_check_n) && !lc_err;
  wire        set_crc   = issue && (opcode == 3'b111) && (dest == 3'b011);
  wire        crc_out   = issue && (opcode == 3'b011) && (dest == 3'b000) && crc_feed[0];
  wire        crc_in    = issue && (opcode == 3'b010) && (src_high == 3'b000) && crc_feed[1];
  wire  [7:0] crc_bits_in = in_pins & in_mask;

  function [31:0] crc_step(input [31:0] c, input [31:0] poly, input d);
    crc_step = {c[30:0], 1'b0} ^ ((d ^ c[31]) ? poly : 32'd0);
  endfunction

  reg [31:0] crc_fed;
  integer    ci;
  always @(*) begin
    crc_fed = crc;
    for (ci = 0; ci < 8; ci = ci + 1)
      if (ci < in_count)
        crc_fed = crc_step(crc_fed, crc_poly_n,
                           crc_out ? osr[ci] : crc_bits_in[in_count - 1 - ci]);
  end

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      crc      <= 32'd0;
      crc_feed <= 2'b00;
      crc_sel  <= 1'b0;
    end else if (sm_rst) begin
      crc      <= 32'd0;
      crc_feed <= 2'b00;
      crc_sel  <= 1'b0;
    end else if (set_crc) begin
      crc_feed <= set_data[2:1];
      if (set_data[0]) begin
        crc_sel <= set_data[4];
        crc     <= set_data[4] ? {crc_init_b, 16'd0} : crc_init;
      end else if (set_data[3]) crc <= {crc[23:0], 8'd0};
    end else if (crc_out || crc_in) begin
      crc <= crc_fed;
    end
  end

  // Random source. A 16-bit Galois LFSR (x^16 + x^14 + x^13 + x^11 + 1) that
  // moves on 8 steps each time a value is drawn: an IN RAND, or an instruction
  // that completes with jitter on. It doesn't move otherwise, so the k-th draw
  // after seeding is the same however the program's timing varies (a host
  // that is slower one run, a bus that answers later): the same seed makes
  // the same random decisions. AUX 0x70 {hi, lo} seeds it (0 counts as 1; the
  // reset seed is 0xACE1). A CTRL state machine reset leaves it alone, so a
  // seed written before a reset still applies.
  //   IN RAND, n (IN source 5): lfsr[7:0] & rand_mask (AUX 0x71, reset 0xFF).
  //     With k mask bits set, the value is 0 with probability 2^-k, so
  //     IN RAND / MOV X, ISR / JMP !X branches that often.
  //   Jitter: each instruction's delay grows by lfsr[10:8] & jit_mask (AUX
  //     0x72, reset 0: off), for timing faults.
  reg  [15:0] lfsr;
  wire        rand_draw;  // (assigned below, once stall is known)
  wire        host_seed = haux && (host_arg == 4'd0) && host_pair;
  wire [15:0] seed      = {host_hi, host_byte};
  wire  [7:0] rand_val  = lfsr[7:0] & rand_mask;
  wire  [2:0] jit       = lfsr[10:8] & jit_mask;
  function [15:0] lfsr_step8(input [15:0] v);
    integer k;
    begin
      lfsr_step8 = v;
      for (k = 0; k < 8; k = k + 1)
        lfsr_step8 = {1'b0, lfsr_step8[15:1]} ^ (lfsr_step8[0] ? 16'hB400 : 16'd0);
    end
  endfunction
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n)         lfsr <= 16'hACE1;
    else if (host_seed) lfsr <= (seed == 16'd0) ? 16'd1 : seed;
    else if (rand_draw) lfsr <= lfsr_step8(lfsr);
  end

  // Timer. Counts state machine cycles, once every 2^tmr_pre (AUX 0x73), up to
  // 255 (it sticks there). IN TIMER, n (IN source 4) reads it and restarts it
  // with its prescaler, so each read gives the time since the last one: with
  // tmr_pre = 0, two IN TIMERs k cycles apart read k (the count includes the
  // reading cycle).
  reg   [7:0] tmr;
  reg   [6:0] tmr_cnt;  // prescaler: cycles since the last read
  wire  [6:0] tmr_low   = 7'h7F >> (3'd7 - tmr_pre);  // the prescaler's low tmr_pre bits
  wire        tmr_tick  = (tmr_cnt & tmr_low) == tmr_low;
  wire  [7:0] tmr_val   = (tmr == 8'hFF) ? 8'hFF : tmr + {7'd0, tmr_tick && sm_exec};
  wire        tmr_read  = issue && (opcode == 3'b010) && (src_high == 3'b100);
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      tmr     <= 8'd0;
      tmr_cnt <= 7'd0;
    end else if (sm_rst || tmr_read) begin
      tmr     <= 8'd0;
      tmr_cnt <= 7'd0;
    end else if (sm_exec) begin
      tmr     <= tmr_val;
      tmr_cnt <= tmr_cnt + 7'd1;
    end
  end

  // Matcher. Watches every byte the program pushes, at bus speed, whether or
  // not the RX FIFO has room for it: a PUSH that moves the ISR into the FIFO,
  // and a non-blocking PUSH dropped because the FIFO is full. (A blocking PUSH
  // on a full FIFO is seen once, when it completes.) mt_idx is the byte's
  // position in the frame: MOV FRAME, src (MOV destination 3; src unused)
  // starts a new frame at position 0 and clears the hit flags.
  // Four rules, each value, mask and {enable, trip, chain, pos[3:0]} (AUX
  // 0x78 + r, 3 bytes). Rule r hits a byte when it is enabled, the byte equals
  // the value in the mask bits, pos is the byte's position (15: any position;
  // positions stop counting at 15) and, with chain, rule r-1 hit an earlier
  // byte of this frame (rule 0 ignores chain). A hit sets the rule's hit flag
  // until the next frame. A hit of a rule with trip set trips the matcher:
  // with mt_cfg[2], IRQ flag mt_cfg[1:0] is set (another state machine can
  // WAIT on it and drive a pin, and the host reads it with SELECT); with
  // mt_cfg[3], the state machine halts, so the bytes around the match stay in
  // the RX FIFO. Tripped rules are also kept in mt_seen until the host writes
  // AUX 0x74. Every AUX data byte returns {mt_seen, mt_hits}.
  reg   [3:0] mt_idx, mt_hits, mt_seen;
  wire        mt_ev    = issue && (opcode == 3'b100) && !push_pull_dir &&
                         !(flag_6 && !isr_full) && (!rx_full || !flag_5);
  wire        mt_frame = issue && (opcode == 3'b101) && (dest == 3'b011);
  wire  [3:0] mt_hit;   // rules hitting the byte pushed now
  wire  [3:0] mt_trip;  // ... with trip set
  wire  [3:0] mt_prev = {mt_hits[2:0], 1'b1};  // rule r-1 hit earlier (rule 0: always)
  genvar      gm;
  generate
    for (gm = 0; gm < 4; gm = gm + 1) begin : rule
      wire [6:0] rc = mt_rcfg[7*gm +: 7];
      assign mt_hit[gm]  = mt_ev && rc[6] &&
                           (((isr ^ mt_val[8*gm +: 8]) & mt_mask[8*gm +: 8]) == 8'd0) &&
                           ((rc[3:0] == 4'hF) || (rc[3:0] == mt_idx)) &&
                           (!rc[4] || mt_prev[gm]);
      assign mt_trip[gm] = mt_hit[gm] && rc[5];
    end
  endgenerate
  wire        mt_tripped = mt_trip != 4'd0;
  assign      mt_halt    = mt_tripped && mt_cfg[3];
  wire  [3:0] mt_irq     = (mt_tripped && mt_cfg[2]) ? (4'd1 << mt_cfg[1:0]) : 4'd0;
  wire        mt_clear   = haux && (host_arg == 4'd4) && (host_idx == 5'd0);
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      mt_idx  <= 4'd0;
      mt_hits <= 4'd0;
      mt_seen <= 4'd0;
    end else begin
      if (sm_rst || mt_frame) begin
        mt_idx  <= 4'd0;
        mt_hits <= 4'd0;
      end else if (mt_ev) begin
        if (mt_idx != 4'hF) mt_idx <= mt_idx + 4'd1;
        mt_hits <= mt_hits | mt_hit;
      end
      if (mt_clear) mt_seen <= 4'd0;
      else          mt_seen <= mt_seen | mt_trip;
    end
  end
  assign aux_rdata = {mt_seen, mt_hits};

  // WAIT GPIO: stall until pin[index] == polarity. WAIT 1 BIT: stall until a
  // bit clock strobe. WAIT 0 BIT: re-align, no stall. WAIT IRQ: stall until
  // IRQ flag index[1:0] == polarity; WAIT 1 IRQ also clears the flag. Source 3
  // is reserved and acts as GPIO.
  localparam [1:0] WAIT_IRQ = 2'd2;
  wire wait_gpio = sm_in[index[2:0]];
  wire wait_cond = (wait_src == WAIT_BIT) ? (!wait_pol || bc_pending) :
                   (wait_src == WAIT_IRQ) ? (irq[index[1:0]] == wait_pol) :
                                            (wait_gpio == wait_pol);

  // IRQ (bit 7 clear): set flag index[1:0], or clear it with bit 6 (Clr). Bit 5
  // (RP2040's Wait) is ignored: wait with WAIT 0 IRQ. A CTRL state machine
  // reset clears all four flags.
  // With bit 7 set the opcode is a subroutine call instead (one level, no stack):
  //   bit 6 clear: CALL address (in this bank): link <= the next {bank, pc}
  //   bit 6 set:   RET: jump to link
  wire [3:0] irq_bit  = 4'd1 << index[1:0];
  wire       irq_op   = issue && (opcode == 3'b110) && !instr_reg[7];
  wire       is_call  = instr_reg[7] && !flag_6;
  reg  [6:0] link;
  wire       irq_take = issue && (opcode == 3'b001) && (wait_src == WAIT_IRQ) && wait_pol &&
                        irq[index[1:0]];
  assign irq_set = ((irq_op && !flag_6) ? irq_bit : 4'd0) | mt_irq;
  assign irq_clr = sm_rst ? 4'hF : ((irq_op && flag_6) || irq_take) ? irq_bit : 4'd0;

  // Instructions that stall (re-execute next cycle without advancing). The
  // delay only starts once the instruction completes; side-set applies anyway.
  wire wait_stall = (opcode == 3'b001) && !wait_cond;
  wire pull_stall = (opcode == 3'b100) && push_pull_dir && !(flag_6 && !osr_empty)
                    && tx_empty && flag_5;
  wire push_stall = (opcode == 3'b100) && !push_pull_dir && !(flag_6 && !isr_full)
                    && rx_full && flag_5;
  wire stall      = wait_stall || pull_stall || push_stall;
  // A random draw: IN RAND, or an instruction completing with jitter on (both
  // in one instruction: one draw, shared)
  assign rand_draw = issue && (((opcode == 3'b010) && (src_high == 3'b101)) ||
                               (!stall && (jit_mask != 3'd0)));

  //MOV INSTRUCTION
  wire [7:0] mov_src_val =
    (mov_src == 3'b000) ? sm_in :
    (mov_src == 3'b001) ? x     :
    (mov_src == 3'b010) ? y     :
    (mov_src == 3'b011) ? 8'h00 :
    (mov_src == 3'b100) ? {7'd0, crc_ok} :
    (mov_src == 3'b101) ? crc[31:24] :
    (mov_src == 3'b110) ? isr   :
                          osr;

  wire [7:0] mov_bitrev = {mov_src_val[0], mov_src_val[1], mov_src_val[2], mov_src_val[3],
                          mov_src_val[4], mov_src_val[5], mov_src_val[6], mov_src_val[7]};

  // MOV op 3 reads a status bit (0 or 1) instead: sources 0-3 IRQ flags 0-3,
  // 4 TX FIFO empty, 5 RX FIFO full, 6 OSR empty, 7 ISR == OSR
  reg mov_status;
  always @(*) case (mov_src)
    3'd4:    mov_status = tx_empty;
    3'd5:    mov_status = rx_full;
    3'd6:    mov_status = osr_empty;
    3'd7:    mov_status = (isr == osr);
    default: mov_status = irq[mov_src[1:0]];
  endcase

  wire [7:0] mov_result =
      (mov_op == 2'b01) ? ~mov_src_val :
      (mov_op == 2'b10) ? mov_bitrev   :
      (mov_op == 2'b11) ? {7'd0, mov_status} :
                          mov_src_val;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
      div_cnt <= 16'd0;
    else if (!running || sm_rst || sm_tick)
      div_cnt <= 16'd0;
    else
      div_cnt <= div_cnt + 16'd1;
  end

  // MAIN FSM
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      pc        <= 0;
      osr       <= 0;
      isr       <= 0;
      x         <= 0;
      y         <= 0;
      pins_out  <= PINS_RESET;
      pins_oe   <= 0;
      osr_count <= 0;
      isr_count <= 0;
      delay_cnt <= 0;
      bank      <= BANK_RESET;
      exec_pending <= 1'b0;
      link      <= 7'd0;
    end else if (sm_rst) begin
      // CTRL soft reset: same as rst_n for the SM, IMEM and SPI untouched
      bank      <= home_bank;
      exec_pending <= 1'b0;
      link      <= 7'd0;
      pc        <= 0;
      osr       <= 0;
      isr       <= 0;
      x         <= 0;
      y         <= 0;
      pins_out  <= PINS_RESET;
      pins_oe   <= 0;
      osr_count <= 0;
      isr_count <= 0;
      delay_cnt <= 0;
    end else begin
    if (sm_exec && delay_cnt != 4'd0) begin
      // Delay cycles after the previous instruction: count down, hold state
      delay_cnt <= delay_cnt - 4'd1;
    end else if (issue) begin
      // EXECUTE (halted SM holds all state)
      case (opcode)
        3'b000: begin  // JMP
          case (condition)
            3'b000: begin
              pc <= address;
            end
            3'b001: begin
              if (x == 0) pc <= address;
              else    pc <= pc_inc;
            end
            3'b010: begin
              if (x != 0) begin
                pc <= address;
                x  <= x - 1;
              end else begin
                pc <= pc_inc;
              end
            end
            3'b011: begin
              if (y == 0) pc <= address;
              else    pc <= pc_inc;
            end
            3'b100: begin
              if (y != 0) begin
                pc <= address;
                y  <= y - 1;
              end else begin
                pc <= pc_inc;
              end
            end
            3'b101: begin
              if (x != y) pc <= address;
              else        pc <= pc_inc;
            end
            3'b110: begin  // PIN0: jump if pin 0 is high (decoded while receiving)
              if (in_pins[0]) pc <= address;
              else          pc <= pc_inc;
            end
            3'b111: begin  // PIN1: jump if pin 1 is high
              if (in_pins[1]) pc <= address;
              else          pc <= pc_inc;
            end
          endcase
        end

        3'b001: begin  // WAIT
          if (wait_cond)
            pc <= pc_inc;
        end

        3'b010: begin // IN
          case(src_high) 
            3'b000: begin //PINS
              isr <= (isr << in_count) | (in_pins & in_mask);
            end
            3'b001: begin //X
              isr <= (isr << in_count) | (x & in_mask);
            end
            3'b010: begin //Y
              isr <= (isr << in_count) | (y & in_mask);
            end
            3'b011: begin //NULL (zeros)
              isr <= (isr << in_count) | (0 & in_mask);
            end
            3'b100: begin //TIMER (and restart it)
              isr <= (isr << in_count) | (tmr_val & in_mask);
            end
            3'b101: begin //RAND
              isr <= (isr << in_count) | (rand_val & in_mask);
            end
            3'b110: begin //ISR
              isr <= (isr << in_count) | (isr & in_mask);
            end
            3'b111: begin //OSR
              isr <= (isr << in_count) | (osr & in_mask);
            end
          endcase
          // widen the sum so 8+8 does not wrap in 4 bits
          if ({1'b0, isr_count} + in_count >= 5'd8)
            isr_count <= 4'd8;
          else
            isr_count <= isr_count + in_count;
          pc <= pc_inc;
        end

        3'b011: begin // OUT
          case(dest) 
              3'b000: begin //PINS(pin_out)
                if (lc_tx) pins_out <= lc_pins_out;  // line coder
                else       pins_out <= (pins_out & ~in_mask) | (osr & in_mask);
              end
              3'b001: begin //X
                x         <= osr & in_mask;
              end
              3'b010: begin //Y
                y         <= osr & in_mask;
              end
              3'b011: begin //NULL(discard)
              end
              3'b100: begin //PINDIRS(pins_oe)
                pins_oe  <= (pins_oe & ~in_mask) | (osr & in_mask);
              end
              3'b101: begin //PC (computed jump; with 6 or more bits a far jump)
                pc       <= osr[4:0] & in_mask[4:0];
                if (in_count >= 4'd6) bank <= osr[6:5] & in_mask[6:5];
              end
              3'b110: begin //ISR
                isr      <= osr & in_mask; 
              end
              3'b111: begin //EXEC (skip)
              end
            endcase
            if (dest != 3'b101) pc <= pc_inc;
            osr <= osr >> in_count;
            // track OSR fill so PULL IfE works
            osr_count <= (osr_count > in_count) ? (osr_count - in_count) : 4'd0;
        end

        3'b100: begin // PUSH/PULL
          if (push_pull_dir) begin // PULL
            if (flag_6 && !osr_empty) begin
              pc <= pc_inc;
            end else if (tx_empty) begin
              if (!flag_5) pc <= pc_inc;
            end else begin
              osr       <= tx_rdata;
              osr_count <= 4'd8;
              pc        <= pc_inc;
            end
          end else begin // PUSH
            if (flag_6 && !isr_full) begin
              pc <= pc_inc;
            end else if (rx_full) begin
              if (!flag_5) pc <= pc_inc;
            end else begin
              isr       <= 8'h00;
              isr_count <= 4'd0;
              pc        <= pc_inc;
            end
          end
        end

        3'b101: begin //MOV
          case(dest) 
            3'b000: begin //PINS(pin_out)
              pins_out <= mov_result;
            end
            3'b001: begin //X
              x <= mov_result;
            end
            3'b010: begin //Y
              y <= mov_result;
            end
            3'b011: begin //FRAME: the matcher starts a new frame (see above)
            end
            3'b100: begin //exec
            end
            3'b101: begin //PC (computed jump, bits 6:5 are the bank: a far jump)
              pc   <= mov_result[4:0];
              bank <= mov_result[6:5];
            end
            3'b110: begin //ISR
              isr <= mov_result;
            end
            3'b111: begin //osr (full: the next OUTs shift it out, PULL IfE waits)
              osr       <= mov_result;
              osr_count <= 4'd8;
            end
            default ;
          endcase
          if (dest != 3'b101) pc <= pc_inc;
        end

        3'b110: begin // IRQ: sets or clears a flag (irq_set / irq_clr above)
          if (!instr_reg[7]) begin
            pc <= pc_inc;
          end else if (is_call) begin  // CALL
            link <= {bank, pc_inc};
            pc   <= address;
          end else begin               // RET
            {bank, pc} <= link;
          end
        end

        3'b111: begin  // SET
          // The immediate is zero-extended: SET PINS also clears uo_out[7:5]
          // (RP2040 would leave pins outside the SET range alone).
          case (dest)
            3'b000: pins_out <= {3'b000, set_data};
            3'b001: x        <= {3'b000, set_data};
            3'b010: y        <= {3'b000, set_data};
            3'b100: pins_oe  <= {3'b000, set_data};
            3'b111: begin  // SET OSR, imm8: the delay field is the top 3 bits
              osr       <= {instr_reg[10:8], set_data};
              osr_count <= 4'd8;
            end
            default: ;  // 3 CRC, 5 LINE, 6 FIFO: handled with their units
          endcase
          pc <= pc_inc;
        end

        default: pc <= pc_inc;
      endcase

      // Side-set drives pin 1 even if the instruction stalls, and wins over
      // the instruction's own write to that pin
      if (side_en)
        pins_out[1] <= side_val;
      if (!stall)
        delay_cnt <= (set_osr ? 4'd0 : {1'b0, delay}) + {1'b0, jit};
      if (exec_pending && !stall)
        exec_pending <= 1'b0;
    end
    // A stuffed bit goes out on its own strobe, whatever the program is doing
    if (lc_strobe && lc_tx_stuff) begin
      pins_out[lc_pin] <= lc_tx_new;
      if (lc_diff) pins_out[lc_pin + 3'd1] <= !lc_tx_new;
    end
    if (host_exec)
      exec_pending <= 1'b1;
    if (host_bank)
      bank <= host_byte[4:3];
    end
  end



  // List all unused inputs to prevent warnings
  wire _unused = &{index[4:2], 1'b0};

`ifdef FORMAL
  `include "pio_props.vh"
`endif

endmodule


// FIFO with optional transactions on either side. With rd_hold set, bytes
// the reader has taken still occupy the FIFO until rd_commit frees them, and
// rd_rewind takes the reader back to the last commit (to resend them). With
// wr_hold set, bytes the writer has added stay invisible to the reader until
// wr_commit, and wr_discard drops them. Without hold, both marks follow the
// pointers, so the FIFO is an ordinary one.
module fifo #(
  parameter DATA_WIDTH = 8,
  parameter ADDR_WIDTH = 2,
  parameter LATCH      = 0   // 1: latch storage (data_in held for a cycle after each write)
) (
  input wire                  clk,
  input wire                  rst_n,
  input wire                  clr,    // synchronous flush
  input wire                  wr_en,
  input wire                  rd_en,
  input wire [DATA_WIDTH-1:0] data_in,
  output wire [DATA_WIDTH-1:0] data_out,
  output wire                 full,   // writer's view: no room
  output wire                 empty,  // reader's view: nothing (committed) to read
  output wire                 drained, // nothing unread or held: everything written is done with
  input wire                  rd_hold,
  input wire                  rd_commit,
  input wire                  rd_rewind,
  input wire                  rd_flush,   // drop everything: the reader catches up with the writer
  input wire                  wr_hold,
  input wire                  wr_commit,
  input wire                  wr_discard
);

  localparam DEPTH = 1 << ADDR_WIDTH;

  reg [ADDR_WIDTH:0] wr_ptr, rd_ptr, rd_mark, wr_mark;

  wire [ADDR_WIDTH:0] rd_lim = rd_hold ? rd_mark : rd_ptr;  // oldest byte still held
  wire [ADDR_WIDTH:0] wr_lim = wr_hold ? wr_mark : wr_ptr;  // end of what the reader may see

  assign full  = (wr_ptr[ADDR_WIDTH] != rd_lim[ADDR_WIDTH]) &&
                 (wr_ptr[ADDR_WIDTH-1:0] == rd_lim[ADDR_WIDTH-1:0]);
  assign empty = (rd_ptr == wr_lim);
  assign drained = (rd_lim == wr_ptr);

  wire               do_wr   = wr_en && !full;
  wire               do_rd   = rd_en && !empty;
  // (if-chains rather than ?: arithmetic, so an unknown control in simulation
  // leaves the pointers alone instead of making them X)
  reg [ADDR_WIDTH:0] wr_next, rd_next;
  always @(*) begin
    wr_next = wr_ptr;
    if (wr_discard) wr_next = wr_mark;
    else if (do_wr) wr_next = wr_ptr + 1'b1;
    rd_next = rd_ptr;
    if (rd_flush)       rd_next = wr_ptr;
    else if (rd_rewind) rd_next = rd_mark;
    else if (do_rd)     rd_next = rd_ptr + 1'b1;
  end

  generate
    if (LATCH) begin : latch_mem
      // Latches (about half the area of enable flip-flops). Each entry's latch
      // is open for the clock cycle after its write, gated by its own flip-flop
      // (one-hot, so no gate can glitch open), and data_in must hold from the
      // write until that cycle ends. A read of the entry while it is open sees
      // data_in, the value being stored.
      reg  [DEPTH-1:0] open_q;
      always @(posedge clk or negedge rst_n) begin
        if (!rst_n) open_q <= {DEPTH{1'b0}};
        else        open_q <= (do_wr && !wr_discard) ?
                              ({{(DEPTH-1){1'b0}}, 1'b1} << wr_ptr[ADDR_WIDTH-1:0]) :
                              {DEPTH{1'b0}};
      end
      wire [DATA_WIDTH*DEPTH-1:0] words;
      genvar gl;
      for (gl = 0; gl < DEPTH; gl = gl + 1) begin : entry
        reg [DATA_WIDTH-1:0] q;
        /* verilator lint_off LATCH */
        always @(*) if (open_q[gl]) q = data_in;
        /* verilator lint_on LATCH */
        assign words[DATA_WIDTH*gl +: DATA_WIDTH] = q;
      end
      assign data_out = words[DATA_WIDTH*rd_ptr[ADDR_WIDTH-1:0] +: DATA_WIDTH];
    end else begin : flop_mem
      reg [DATA_WIDTH-1:0] mem [0:DEPTH-1];
      always @(posedge clk) begin
        if (do_wr && !wr_discard)
          mem[wr_ptr[ADDR_WIDTH-1:0]] <= data_in;
      end
      assign data_out = mem[rd_ptr[ADDR_WIDTH-1:0]];
    end
  endgenerate

  always @ (posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      wr_ptr  <= 0;
      rd_ptr  <= 0;
      rd_mark <= 0;
      wr_mark <= 0;
    end else if (clr) begin
      wr_ptr  <= 0;
      rd_ptr  <= 0;
      rd_mark <= 0;
      wr_mark <= 0;
    end else begin
      wr_ptr <= wr_next;
      rd_ptr <= rd_next;
      if (!rd_hold || rd_commit || rd_flush) rd_mark <= rd_next;
      if (!wr_hold || wr_commit) wr_mark <= wr_next;
    end
  end

endmodule


// SPI host interface: mode 0 (CPOL=0, CPHA=0), MSB first, single device.
// SCK must be <= clk/8.
//
// Each cs_n-low transaction starts with a command byte {op[3:0], arg[3:0]};
// MISO returns the status byte while the command shifts in.
// Commands marked * go to the state machines chosen by SELECT (SM0 after
// reset); STATUS and READ_RX read the lowest-numbered selected one.
//   0x00  STATUS      clear sticky tx_ovf / rx_udf (after reporting them)
//   0x1a  WRITE_IMEM* {hi, lo} pairs, written at a, a+1, ... (wraps at 32) in
//                     the IMEM bank of each selected state machine
//   0x5a  WRITE_IMEM* same, starting at 16 + a
//   0x20  WRITE_TX*   data bytes into TX FIFO (dropped + tx_ovf when full)
//   0x30  READ_RX*    data bytes out of RX FIFO (0x00 + rx_udf when empty)
//   0x4c  CTRL*       c[0] running <= c[0], c[1] step, c[2] SM reset, c[3] FIFO flush
//   0x60  CLKDIV*     {hi, lo}: the SM executes once every {hi, lo} + 1 clocks
//   0x7s  AUX*        s = 0 random seed {hi, lo}; 1 RAND mask; 2 jitter mask; 3 timer
//                     prescaler; 4 matcher {halt, IRQ on, IRQ flag[1:0]} (and clear
//                     mt_seen); 8-B rule s-8: value, mask, {en, -, trip, chain, pos}.
//                     Each data byte returns {mt_seen, mt_hits} (see pio_sm)
//   0x80  PINCFG      {pin3, pin2, pin1, pin0} pad modes, 2 bits each (see above)
//   0xB0  LINECFG*    2 bytes: line coder setup bits 7:0, then 11:8
//   0xAs  CRC*        4 bytes, MSB first: s = 0 polynomial, 1 start value, 2 check value
//                     (setup B: s = 4-6, 2 bytes); one setup per block, no reset
//   0x9p  BITCLK*     p = {resync enable, resync pin}, then optional {hi, lo}: the bit
//                     clock period in quarter state machine cycles (default 40)
//   0xC0  SMCFG*      1 byte: [2:0] pin base, [4:3] IMEM bank, [5] FIFO transactions
//   0xD0  OWNER       1 or 2 bytes: physical pin k is driven by state machine
//                     {second[k], first[k]} (default 0: SM0); one byte clears the second
//   0xEm  SELECT      m[k] SM k: the state machines * commands go to; a following
//                     byte returns the IRQ flags {block 1, block 0}
//   0xF0  EXEC*       {hi, lo}: the state machine runs this instruction once, next
//                     (even while halted), without advancing its PC. One EXEC
//                     register for all four: a pending EXEC runs the latest word
// Status: {running, tx_full, tx_empty, rx_full, rx_empty, tx_ovf, rx_udf, 1}
module spi_host_if (
  input  wire        clk,
  input  wire        rst_n,
  input  wire        sck,
  input  wire        cs_n,
  input  wire        mosi,
  output wire        miso,
  input  wire        running,  // of the state machine STATUS reads
  input  wire        tx_full,
  input  wire        tx_empty,
  input  wire        rx_full,
  input  wire        rx_empty,
  input  wire  [7:0] rx_rdata,
  input  wire  [7:0] aux_rdata,  // AUX readback of the state machine STATUS reads
  output reg         imem_we,
  output reg   [4:0] imem_addr,
  output reg  [15:0] imem_wdata,
  output reg         tx_wr_en,
  output reg   [7:0] tx_wdata,   // held until the next WRITE_TX byte (the TX FIFO's latches need it)
  output reg  [15:0] exec_word,  // EXEC: the last {hi, lo}, shared by all state machines
  output reg         rx_rd_en,
  output reg   [3:0] sel,
  input  wire  [7:0] irq,
  output reg   [7:0] pincfg,
  output reg   [7:0] owner_lo,
  output reg   [7:0] owner_hi,
  // Host bus to the state machines (see pio_sm)
  output wire        host_cmd,
  output wire        host_data,
  output wire  [3:0] host_op,
  output wire  [3:0] host_arg,
  output wire  [4:0] host_idx,
  output wire  [7:0] host_byte,
  output wire  [7:0] host_hi,
  output wire        host_pair
);

  localparam CMD_STATUS     = 4'h0;
  localparam CMD_WRITE_IMEM = 4'h1;
  localparam CMD_WRITE_TX   = 4'h2;
  localparam CMD_READ_RX    = 4'h3;
  localparam CMD_CTRL       = 4'h4;
  localparam CMD_WRITE_IMEM_HI = 4'h5;  // WRITE_IMEM starting at 16 + a
  localparam CMD_CLKDIV     = 4'h6;
  localparam CMD_AUX        = 4'h7;  // random source, jitter, timer, matcher
  localparam CMD_PINCFG     = 4'h8;
  localparam CMD_BITCLK     = 4'h9;  // arg {resync enable, pin}, then {hi, lo} bitdiv
  localparam CMD_OWNER      = 4'hD;
  localparam CMD_SELECT     = 4'hE;
  localparam CMD_EXEC       = 4'hF;
  localparam [7:0] PINCFG_RESET = 8'h02;  // pin 0 open drain, pins 1-3 off

  // 2-flop synchronizers; a third sck/cs_n flop gives edge detection.
  // mosi uses the same depth so it lines up with sck.
  reg [2:0] sck_q;
  reg [2:0] cs_q;
  reg [1:0] mosi_q;

  wire sck_rise  = sck_q[1] & ~sck_q[2];
  wire sck_fall  = ~sck_q[1] & sck_q[2];
  wire cs_active = ~cs_q[1];
  wire cs_start  = cs_q[2] & ~cs_q[1];

  reg [2:0] bit_cnt;
  reg [6:0] rx_shift;   // bit 7 of a byte arrives with its last SCK rise
  reg [7:0] tx_shift;
  reg       have_cmd;   // command byte received this transaction
  reg [3:0] cmd_op;
  reg [4:0] addr;       // WRITE_IMEM word address
  reg [7:0] hi_byte;    // WRITE_IMEM high byte waiting for its low byte
  reg       hi_valid;
  reg       load_next;  // byte boundary: load tx_shift on the next sck fall
  reg       rx_slot;    // tx_shift holds a READ_RX byte not yet clocked out
  reg       rx_slot_valid;
  reg       tx_ovf;
  reg       rx_udf;
  reg [3:0] cmd_arg;    // low nibble of the command byte
  reg [4:0] didx;       // data bytes so far in this transaction (saturates)


  wire [7:0] rx_byte   = {rx_shift[6:0], mosi_q[1]};
  wire       byte_done = cs_active && sck_rise && (bit_cnt == 3'd7);

  // Commands with {hi, lo} pairs: WRITE_IMEM, BITCLK, CLKDIV, EXEC, AUX seed (0x70)
  wire       paired    = (cmd_op == CMD_WRITE_IMEM) || (cmd_op == CMD_WRITE_IMEM_HI) ||
                         (cmd_op == CMD_BITCLK) || (cmd_op == CMD_CLKDIV) ||
                         (cmd_op == CMD_EXEC) || (cmd_op == CMD_AUX && cmd_arg == 4'd0);
  assign host_cmd  = byte_done && !have_cmd;
  assign host_data = byte_done && have_cmd;
  assign host_op   = have_cmd ? cmd_op  : rx_byte[7:4];
  assign host_arg  = have_cmd ? cmd_arg : rx_byte[3:0];
  assign host_idx  = didx;
  assign host_byte = rx_byte;
  assign host_hi   = hi_byte;
  assign host_pair = hi_valid;
  wire [7:0] status    = {running, tx_full, tx_empty, rx_full, rx_empty,
                          tx_ovf, rx_udf, 1'b1};

  assign miso = cs_active & tx_shift[7];

  // EXEC: one instruction register for all four state machines, written on the
  // same edge the selected ones take the pair (host_pair), so it is the one
  // they run. No reset: nothing reads it until an EXEC has written it.
  always @(posedge clk) begin
    if (host_data && cmd_op == CMD_EXEC && hi_valid) exec_word <= {hi_byte, rx_byte};
  end

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      sck_q         <= 3'b000;
      cs_q          <= 3'b111;
      mosi_q        <= 2'b00;
      bit_cnt       <= 0;
      rx_shift      <= 0;
      tx_shift      <= 0;
      have_cmd      <= 0;
      cmd_op        <= 0;
      addr          <= 0;
      hi_byte       <= 0;
      hi_valid      <= 0;
      load_next     <= 0;
      rx_slot       <= 0;
      rx_slot_valid <= 0;
      tx_ovf        <= 0;
      rx_udf        <= 0;
      cmd_arg       <= 0;
      didx          <= 0;
      imem_we       <= 0;
      imem_addr     <= 0;
      imem_wdata    <= 0;
      tx_wr_en      <= 0;
      tx_wdata      <= 0;
      rx_rd_en      <= 0;
      sel           <= 4'b0001;
      pincfg        <= PINCFG_RESET;
      owner_lo      <= 8'h00;
      owner_hi      <= 8'h00;
    end else begin
      sck_q  <= {sck_q[1:0], sck};
      cs_q   <= {cs_q[1:0], cs_n};
      mosi_q <= {mosi_q[0], mosi};

      // Strobes are one-shot
      imem_we  <= 1'b0;
      tx_wr_en <= 1'b0;
      rx_rd_en <= 1'b0;

      if (!cs_active) begin
        bit_cnt   <= 0;
        have_cmd  <= 0;
        hi_valid  <= 0;
        load_next <= 0;
        rx_slot   <= 0;
      end else if (cs_start) begin
        tx_shift <= status;
      end else begin
        if (sck_rise) begin
          rx_shift <= rx_byte[6:0];
          bit_cnt  <= bit_cnt + 1;
          // Commit a READ_RX pop only once its first bit is actually clocked,
          // so the trailing sck fall of a transaction doesn't eat a byte.
          if (rx_slot) begin
            if (rx_slot_valid) rx_rd_en <= 1'b1;
            else               rx_udf   <= 1'b1;
            rx_slot <= 1'b0;
          end
        end

        if (byte_done) begin
          load_next <= 1'b1;
          if (!have_cmd) begin
            have_cmd <= 1'b1;
            cmd_op   <= rx_byte[7:4];
            cmd_arg  <= rx_byte[3:0];
            didx     <= 5'd0;
            addr     <= {rx_byte[7:4] == CMD_WRITE_IMEM_HI, rx_byte[3:0]};
            case (rx_byte[7:4])
              CMD_STATUS: begin
                tx_ovf <= 1'b0;
                rx_udf <= 1'b0;
              end
              CMD_SELECT: sel <= rx_byte[3:0];
              default: ;
            endcase
          end else begin
            if (didx != 5'd31) didx <= didx + 5'd1;
            // {hi, lo} pairs: the state machines take the pair (host_pair) on its low byte
            if (paired) begin
              hi_byte  <= rx_byte;
              hi_valid <= !hi_valid;
            end
            case (cmd_op)
              CMD_PINCFG: if (didx == 5'd0) pincfg <= rx_byte;
              CMD_OWNER: begin
                if (didx == 5'd0) begin
                  owner_lo <= rx_byte;
                  owner_hi <= 8'h00;
                end
                if (didx == 5'd1) owner_hi <= rx_byte;
              end
              CMD_WRITE_IMEM, CMD_WRITE_IMEM_HI: if (hi_valid) begin
                imem_we    <= 1'b1;
                imem_addr  <= addr;
                imem_wdata <= {hi_byte, rx_byte};
                addr       <= addr + 1;
              end
              CMD_WRITE_TX: begin
                if (tx_full) begin
                  tx_ovf <= 1'b1;
                end else begin
                  tx_wr_en <= 1'b1;
                  tx_wdata <= rx_byte;
                end
              end
              default: ;  // READ_RX ignores MOSI; unknown ops are ignored
            endcase
          end
        end

        if (sck_fall) begin
          if (load_next) begin
            load_next <= 1'b0;
            if (have_cmd && cmd_op == CMD_READ_RX) begin
              tx_shift      <= rx_empty ? 8'h00 : rx_rdata;
              rx_slot       <= 1'b1;
              rx_slot_valid <= !rx_empty;
            end else if (have_cmd && cmd_op == CMD_SELECT) begin
              tx_shift <= irq;
            end else if (have_cmd && cmd_op == CMD_AUX) begin
              tx_shift <= aux_rdata;
            end else begin
              tx_shift <= 8'h00;
            end
          end else begin
            tx_shift <= {tx_shift[6:0], 1'b0};
          end
        end
      end
    end
  end

endmodule
