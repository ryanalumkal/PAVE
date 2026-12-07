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
  wire  [3:0] exec_pend;      // each state machine's EXEC register holds an instruction
  wire  [7:0] pincfg;
  // OWNER: physical pin k is driven by state machine {owner_hi[k], owner_lo[k]}
  wire  [7:0] owner_lo, owner_hi;

  // Per state machine (index = state machine number)
  wire  [7:0] out0, out1, out2, out3, oe0, oe1, oe2, oe3;  // physical pins (rotated)
  wire  [3:0] running, tx_full, tx_drained, rx_full, rx_empty;
  wire  [7:0] rx_rdata0, rx_rdata1, rx_rdata2, rx_rdata3;
  wire  [7:0] aux_rdata0, aux_rdata1, aux_rdata2, aux_rdata3;
  wire  [3:0] irq_b0, irq_b1;

  // Event bus (event_bus): per state machine k at bits [w*k +: w]
  wire  [7:0] ev;
  wire [31:0] ev_set, ev_clr, ch_push_data, ch_rdata;
  wire  [3:0] sync_rel, sync_arr, sync_arrive, sync_take, sm_reset;
  wire  [3:0] ch_push_req, ch_pull_req, ch_full_k, ch_empty_k, ch_full, ch_empty;
  wire  [7:0] ch_push_ch, ch_pull_ch;
  wire  [7:0] host_ev_set, host_ev_clr;
  wire  [3:0] sync_mask, ch_flush;

  // Shared data memory (dmem): per state machine k at bits [w*k +: w]
  wire  [3:0] mem_req, mem_we, mem_gnt, mem_rvalid;
  wire [43:0] mem_addr;
  wire [31:0] mem_wdata;
  wire  [7:0] mem_rdata, mem_hbuf;
  wire        mem_adv;
  wire  [7:0] cfg_rdata0, cfg_rdata1, cfg_rdata2, cfg_rdata3;

  dmem data_mem (
    .clk(clk), .rst_n(rst_n),
    .req(mem_req), .we(mem_we), .addr(mem_addr), .wdata(mem_wdata),
    .gnt(mem_gnt), .rvalid(mem_rvalid), .rdata(mem_rdata),
    .host_data(host_data), .host_op(host_op), .host_arg(host_arg), .host_byte(host_byte),
    .host_hi(host_hi), .host_pair(host_pair), .mem_adv(mem_adv), .hbuf_out(mem_hbuf)
  );

  event_bus bus (
    .clk(clk), .rst_n(rst_n),
    .sm_ev_set(ev_set), .sm_ev_clr(ev_clr), .sm_arrive(sync_arrive), .sm_take(sync_take),
    .sm_reset(sm_reset), .push_req(ch_push_req), .push_ch(ch_push_ch), .push_data(ch_push_data),
    .pull_req(ch_pull_req), .pull_ch(ch_pull_ch),
    .host_ev_set(host_ev_set), .host_ev_clr(host_ev_clr), .sync_mask(sync_mask), .ch_flush(ch_flush),
    .ev(ev), .arrived(sync_arr), .released(sync_rel),
    .ch_full_k(ch_full_k), .ch_empty_k(ch_empty_k), .ch_rdata_k(ch_rdata),
    .ch_full(ch_full), .ch_empty(ch_empty)
  );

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
    .exec_pend(exec_pend[1:0]),
    .ev(ev), .ev_set(ev_set[15:0]), .ev_clr(ev_clr[15:0]),
    .sync_rel(sync_rel[1:0]), .sync_arrive(sync_arrive[1:0]), .sync_take(sync_take[1:0]),
    .sm_reset(sm_reset[1:0]),
    .ch_push_req(ch_push_req[1:0]), .ch_push_ch(ch_push_ch[3:0]),
    .ch_push_data(ch_push_data[15:0]), .ch_full(ch_full_k[1:0]),
    .ch_pull_req(ch_pull_req[1:0]), .ch_pull_ch(ch_pull_ch[3:0]),
    .ch_empty(ch_empty_k[1:0]), .ch_rdata(ch_rdata[15:0]),
    .out0(out0), .out1(out1), .oe0(oe0), .oe1(oe1), .irq(irq_b0),
    .running(running[1:0]), .tx_full(tx_full[1:0]), .tx_drained(tx_drained[1:0]),
    .rx_full(rx_full[1:0]), .rx_empty(rx_empty[1:0]), .rx_rdata0(rx_rdata0), .rx_rdata1(rx_rdata1),
    .aux_rdata0(aux_rdata0), .aux_rdata1(aux_rdata1),
    .mem_req(mem_req[1:0]), .mem_we(mem_we[1:0]), .mem_addr(mem_addr[21:0]),
    .mem_wdata(mem_wdata[15:0]), .mem_gnt(mem_gnt[1:0]), .mem_rvalid(mem_rvalid[1:0]),
    .mem_rdata(mem_rdata), .cfg_rdata0(cfg_rdata0), .cfg_rdata1(cfg_rdata1)
  );

  pio_block blk1 (
    .clk(clk), .rst_n(rst_n), .sm_in(sm_in),
    .host_sel(host_sel[3:2]), .host_cmd(host_cmd), .host_data(host_data), .host_op(host_op),
    .host_arg(host_arg), .host_idx(host_idx), .host_byte(host_byte), .host_hi(host_hi),
    .host_pair(host_pair), .host_imem_we(host_imem_we), .host_imem_addr(host_imem_addr),
    .host_imem_wdata(host_imem_wdata),
    .host_tx_wr(host_tx_wr_en), .host_tx_wdata(host_tx_wdata),
    .host_rx_rd({host_rx_rd_en && rsel == 2'd3, host_rx_rd_en && rsel == 2'd2}),
    .exec_pend(exec_pend[3:2]),
    .ev(ev), .ev_set(ev_set[31:16]), .ev_clr(ev_clr[31:16]),
    .sync_rel(sync_rel[3:2]), .sync_arrive(sync_arrive[3:2]), .sync_take(sync_take[3:2]),
    .sm_reset(sm_reset[3:2]),
    .ch_push_req(ch_push_req[3:2]), .ch_push_ch(ch_push_ch[7:4]),
    .ch_push_data(ch_push_data[31:16]), .ch_full(ch_full_k[3:2]),
    .ch_pull_req(ch_pull_req[3:2]), .ch_pull_ch(ch_pull_ch[7:4]),
    .ch_empty(ch_empty_k[3:2]), .ch_rdata(ch_rdata[31:16]),
    .out0(out2), .out1(out3), .oe0(oe2), .oe1(oe3), .irq(irq_b1),
    .running(running[3:2]), .tx_full(tx_full[3:2]), .tx_drained(tx_drained[3:2]),
    .rx_full(rx_full[3:2]), .rx_empty(rx_empty[3:2]), .rx_rdata0(rx_rdata2), .rx_rdata1(rx_rdata3),
    .aux_rdata0(aux_rdata2), .aux_rdata1(aux_rdata3),
    .mem_req(mem_req[3:2]), .mem_we(mem_we[3:2]), .mem_addr(mem_addr[43:22]),
    .mem_wdata(mem_wdata[31:16]), .mem_gnt(mem_gnt[3:2]), .mem_rvalid(mem_rvalid[3:2]),
    .mem_rdata(mem_rdata), .cfg_rdata0(cfg_rdata2), .cfg_rdata1(cfg_rdata3)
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
    .cfg_rdata ((rsel == 2'd0) ? cfg_rdata0 : (rsel == 2'd1) ? cfg_rdata1 :
                (rsel == 2'd2) ? cfg_rdata2 : cfg_rdata3),
    .mem_rdata (mem_hbuf),
    .mem_adv   (mem_adv),
    .imem_we   (host_imem_we),
    .imem_addr (host_imem_addr),
    .imem_wdata(host_imem_wdata),
    .tx_wr_en  (host_tx_wr_en),
    .tx_wdata  (host_tx_wdata),
    .exec_pend (exec_pend),
    .rx_rd_en  (host_rx_rd_en),
    .sel       (host_sel),
    .irq       ({irq_b1, irq_b0}),
    .pincfg    (pincfg),
    .ev        (ev),
    .sync_arrived (sync_arr),
    .sync_released(sync_rel),
    .ch_full   (ch_full),
    .ch_empty  (ch_empty),
    .ev_set    (host_ev_set),
    .ev_clr    (host_ev_clr),
    .sync_mask (sync_mask),
    .ch_flush  (ch_flush),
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


// One PIO block: two state machines, their 256-word instruction memory (eight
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
  output wire  [1:0] exec_pend,      // EXEC register full, per state machine
  // Event bus (event_bus), per state machine packed {sm1, sm0}
  input  wire  [7:0] ev,
  output wire [15:0] ev_set,
  output wire [15:0] ev_clr,
  input  wire  [1:0] sync_rel,
  output wire  [1:0] sync_arrive,
  output wire  [1:0] sync_take,
  output wire  [1:0] sm_reset,
  output wire  [1:0] ch_push_req,
  output wire  [3:0] ch_push_ch,
  output wire [15:0] ch_push_data,
  input  wire  [1:0] ch_full,
  output wire  [1:0] ch_pull_req,
  output wire  [3:0] ch_pull_ch,
  input  wire  [1:0] ch_empty,
  input  wire [15:0] ch_rdata,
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
  output wire  [7:0] aux_rdata1,
  // Data memory (dmem), per state machine packed {sm1, sm0}
  output wire  [1:0] mem_req,
  output wire  [1:0] mem_we,
  output wire [21:0] mem_addr,
  output wire [15:0] mem_wdata,
  input  wire  [1:0] mem_gnt,
  input  wire  [1:0] mem_rvalid,
  input  wire  [7:0] mem_rdata,
  output wire  [7:0] cfg_rdata0,     // DMASTAT readback of each state machine
  output wire  [7:0] cfg_rdata1
);

  wire  [4:0] pc0, pc1;
  wire  [2:0] bank0, bank1;  // the bank each state machine runs now
  wire  [2:0] home0, home1;  // SMCFG banks: WRITE_IMEM targets
  wire  [7:0] fetch0, fetch1;  // {bank, pc} each state machine runs next
  wire  [2:0] base0, base1;  // pin base: SM pin i is physical pin (i + base) mod 8
  wire  [7:0] smo0, smo1, smoe0, smoe1;  // state machine pins (not rotated)
  wire  [3:0] irq_set0, irq_set1, irq_clr0, irq_clr1;
  wire        tx_empty0, tx_empty1;

  // IMEM write port: no reset, so a program survives rst_n. Writes are allowed
  // while running (like RP2040 PIO). WRITE_IMEM writes the bank of every
  // selected state machine.
  wire  [7:0] imem_bank_we;
  wire  [4:0] imem_addr;
  wire [15:0] imem_wdata;
`ifdef FORMAL
  // Formal: the solver may write any word to any address on any cycle. That is
  // a superset of what the SPI host can do, so properties must hold for ANY
  // program, including one rewritten while running.
  (* anyseq *) reg  [7:0] f_imem_bank_we;
  (* anyseq *) reg  [4:0] f_imem_addr;
  (* anyseq *) reg [15:0] f_imem_wdata;
  assign imem_bank_we = f_imem_bank_we;
  assign imem_addr    = f_imem_addr;
  assign imem_wdata   = f_imem_wdata;
`else
  assign imem_bank_we = {8{host_imem_we}} &
                        (({8{host_sel[0]}} & (8'd1 << home0)) | ({8{host_sel[1]}} & (8'd1 << home1)));
  assign imem_addr    = host_imem_addr;
  assign imem_wdata   = host_imem_wdata;
`endif

  // The block's instruction memory and the fetch unit that feeds both state
  // machines from it (see imem_fetch)
  wire [15:0] instr0, instr1;
  wire        instr_ok0, instr_ok1;
  imem_fetch imem (
    .clk(clk), .rst_n(rst_n),
    .fetch0(fetch0), .fetch1(fetch1), .cur0({bank0, pc0}), .cur1({bank1, pc1}),
    .wr_bank_we(imem_bank_we), .wr_addr(imem_addr), .wr_data(imem_wdata),
    .instr0(instr0), .instr1(instr1), .ok0(instr_ok0), .ok1(instr_ok1)
  );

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
  // INMAP (PINCTL[4]): state machine pin i reads physical pin map[3i+2:3i]
  function [7:0] inmap(input [7:0] v, input [23:0] m);
    integer i;
    begin
      for (i = 0; i < 8; i = i + 1) inmap[i] = v[m[3*i +: 3]];
    end
  endfunction
  wire [23:0] in_map0, in_map1;
  wire        in_map_on0, in_map_on1;
  wire  [7:0] smi0 = in_map_on0 ? inmap(sm_in, in_map0) : rotr(sm_in, base0);
  wire  [7:0] smi1 = in_map_on1 ? inmap(sm_in, in_map1) : rotr(sm_in, base1);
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

  pio_sm #(.BANK_RESET(3'd0)) sm0 (
    .clk(clk), .rst_n(rst_n), .instr(instr0), .instr_ok(instr_ok0), .pc(pc0), .bank(bank0),
    .fetch_addr(fetch0), .home_bank(home0), .base(base0),
    .sm_in(smi0), .pins_out(smo0), .pins_oe_out(smoe0),
    .in_map(in_map0), .in_map_on(in_map_on0),
    .irq(irq), .irq_set(irq_set0), .irq_clr(irq_clr0),
    .ev(ev), .ev_set(ev_set[8*0 +: 8]), .ev_clr(ev_clr[8*0 +: 8]),
    .sync_rel(sync_rel[0]), .sync_arrive(sync_arrive[0]), .sync_take(sync_take[0]),
    .ch_push_req(ch_push_req[0]), .ch_push_ch(ch_push_ch[2*0 +: 2]),
    .ch_push_data(ch_push_data[8*0 +: 8]), .ch_full(ch_full[0]),
    .ch_pull_req(ch_pull_req[0]), .ch_pull_ch(ch_pull_ch[2*0 +: 2]),
    .ch_empty(ch_empty[0]), .ch_rdata(ch_rdata[8*0 +: 8]), .sm_reset(sm_reset[0]),
    .host_en(host_sel[0]), .host_cmd(host_cmd), .host_data(host_data), .host_op(host_op),
    .host_arg(host_arg), .host_idx(host_idx), .host_byte(host_byte), .host_hi(host_hi),
    .host_pair(host_pair),
    .host_tx_wr(host_tx_wr && host_sel[0]), .host_tx_wdata(host_tx_wdata),
    .host_rx_rd(host_rx_rd[0]), .exec_pending(exec_pend[0]),
    .crc_poly(crc_poly), .crc_init(crc_init), .crc_check(crc_check),
    .crc_poly_b(crc_poly_b), .crc_init_b(crc_init_b), .crc_check_b(crc_check_b),
    .running(running[0]), .tx_full(tx_full[0]), .tx_fifo_empty(tx_empty0), .tx_drained(tx_drained[0]),
    .rx_fifo_full(rx_full[0]), .rx_empty(rx_empty[0]), .rx_rdata(rx_rdata0),
    .aux_rdata(aux_rdata0),
    .mem_req(mem_req[0]), .mem_we(mem_we[0]), .mem_addr(mem_addr[11*0 +: 11]),
    .mem_wdata(mem_wdata[8*0 +: 8]), .mem_gnt(mem_gnt[0]), .mem_rvalid(mem_rvalid[0]),
    .mem_rdata(mem_rdata), .cfg_rdata(cfg_rdata0)
  );

  pio_sm #(.BANK_RESET(3'd1)) sm1 (
    .clk(clk), .rst_n(rst_n), .instr(instr1), .instr_ok(instr_ok1), .pc(pc1), .bank(bank1),
    .fetch_addr(fetch1), .home_bank(home1), .base(base1),
    .sm_in(smi1), .pins_out(smo1), .pins_oe_out(smoe1),
    .in_map(in_map1), .in_map_on(in_map_on1),
    .irq(irq), .irq_set(irq_set1), .irq_clr(irq_clr1),
    .ev(ev), .ev_set(ev_set[8*1 +: 8]), .ev_clr(ev_clr[8*1 +: 8]),
    .sync_rel(sync_rel[1]), .sync_arrive(sync_arrive[1]), .sync_take(sync_take[1]),
    .ch_push_req(ch_push_req[1]), .ch_push_ch(ch_push_ch[2*1 +: 2]),
    .ch_push_data(ch_push_data[8*1 +: 8]), .ch_full(ch_full[1]),
    .ch_pull_req(ch_pull_req[1]), .ch_pull_ch(ch_pull_ch[2*1 +: 2]),
    .ch_empty(ch_empty[1]), .ch_rdata(ch_rdata[8*1 +: 8]), .sm_reset(sm_reset[1]),
    .host_en(host_sel[1]), .host_cmd(host_cmd), .host_data(host_data), .host_op(host_op),
    .host_arg(host_arg), .host_idx(host_idx), .host_byte(host_byte), .host_hi(host_hi),
    .host_pair(host_pair),
    .host_tx_wr(host_tx_wr && host_sel[1]), .host_tx_wdata(host_tx_wdata),
    .host_rx_rd(host_rx_rd[1]), .exec_pending(exec_pend[1]),
    .crc_poly(crc_poly), .crc_init(crc_init), .crc_check(crc_check),
    .crc_poly_b(crc_poly_b), .crc_init_b(crc_init_b), .crc_check_b(crc_check_b),
    .running(running[1]), .tx_full(tx_full[1]), .tx_fifo_empty(tx_empty1), .tx_drained(tx_drained[1]),
    .rx_fifo_full(rx_full[1]), .rx_empty(rx_empty[1]), .rx_rdata(rx_rdata1),
    .aux_rdata(aux_rdata1),
    .mem_req(mem_req[1]), .mem_we(mem_we[1]), .mem_addr(mem_addr[11*1 +: 11]),
    .mem_wdata(mem_wdata[8*1 +: 8]), .mem_gnt(mem_gnt[1]), .mem_rvalid(mem_rvalid[1]),
    .mem_rdata(mem_rdata), .cfg_rdata(cfg_rdata1)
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
  parameter [2:0] BANK_RESET = 3'd0  // the IMEM bank this state machine runs after reset
) (
  input  wire        clk,
  input  wire        rst_n,
  input  wire [15:0] instr,     // IMEM word at {bank, pc}
  input  wire        instr_ok,  // instr really is the word at {bank, pc} (see imem_fetch)
  output reg   [4:0] pc,
  output reg   [2:0] bank,      // the IMEM bank running now (far jumps change it)
  output wire  [7:0] fetch_addr, // {bank, pc} after this clock edge: the IMEM read address
  output reg   [2:0] home_bank, // SMCFG bank: where WRITE_IMEM writes, and reset starts
  output reg   [2:0] base,      // pin base (the top level rotates the pins by it)
  input  wire  [7:0] sm_in,     // input pins, already mapped (pin base or input map)
  output reg   [7:0] pins_out,
  output wire  [7:0] pins_oe_out, // PINDIRS, released while halted if PINCTL says so
  output reg  [23:0] in_map,    // INMAP: state machine pin i reads physical pin in_map[3i+2:3i]
  output wire        in_map_on, // ... instead of the pin base rotation
  input  wire  [3:0] irq,       // shared IRQ flags
  output wire  [3:0] irq_set,
  output wire  [3:0] irq_clr,
  // Event bus (event_bus): global flags, barrier, byte channels
  input  wire  [7:0] ev,
  output wire  [7:0] ev_set,
  output wire  [7:0] ev_clr,
  input  wire        sync_rel,  // the barrier released this state machine
  output wire        sync_arrive,
  output wire        sync_take,
  output wire        ch_push_req,
  output wire  [1:0] ch_push_ch,
  output wire  [7:0] ch_push_data,
  input  wire        ch_full,
  output wire        ch_pull_req,
  output wire  [1:0] ch_pull_ch,
  input  wire        ch_empty,
  input  wire  [7:0] ch_rdata,
  output wire        sm_reset,  // CTRL state machine reset, or a timed-out WAIT SYNC (the event bus drops its barrier state)
  // Data memory (dmem): one access at a time, from registered state
  output wire        mem_req,
  output wire        mem_we,
  output wire [10:0] mem_addr,
  output wire  [7:0] mem_wdata,
  input  wire        mem_gnt,    // the access goes ahead this cycle
  input  wire        mem_rvalid, // the read granted last cycle returns mem_rdata now
  input  wire  [7:0] mem_rdata,
  output wire  [7:0] cfg_rdata,  // DMASTAT (SMCFG 0xC6) reply byte host_idx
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
  output reg         exec_pending, // the EXEC register holds an instruction to run
  // CRC setup, shared by the block's state machines (in pio_block)
  input  wire [31:0] crc_poly,     // setup A, left-aligned
  input  wire [31:0] crc_init,
  input  wire [31:0] crc_check,
  input  wire [15:0] crc_poly_b,   // setup B: the top 16 bits
  input  wire [15:0] crc_init_b,
  input  wire [15:0] crc_check_b,
  output reg         running,
  output wire        tx_full,
  output wire        tx_fifo_empty, // the TX FIFO has nothing left to PULL
  output wire        tx_drained, // nothing unread or held (TX_EMPTY in the host's STATUS)
  output wire        rx_fifo_full,  // the RX FIFO is full (STATUS)
  output wire        rx_empty,
  output wire  [7:0] rx_rdata,
  output wire  [7:0] aux_rdata  // AUX readback: matcher {mt_seen, mt_hits}
);

  reg [7:0] pins_oe;  // PINDIRS
  // PINCTL[3]: while the state machine is halted its PINDIRS read as 0, so
  // bidirectional pads it drives are released (and drive again on resume)
  assign pins_oe_out = (pinctl[3] && !running) ? 8'h00 : pins_oe;
  assign in_map_on   = pinctl[4];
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
  reg   [5:0] mt_cfg;     // 0x74: {flag[2], global, halt on trip, IRQ on trip, flag[1:0]}
  // 0x78-0x7B: rule r's value, mask and {enable, -, trip, chain, pos}, 8 or 7
  // bits per rule (rule r at bits 8r / 7r)
  reg  [31:0] mt_val, mt_mask;
  reg  [27:0] mt_rcfg;  // {enable, trip, chain, pos[3:0]} per rule
  wire        mt_halt;        // a rule tripped with halt on: stop running
  // SMCFG sub-commands (0xC1-0xC3): pins and channels
  reg   [4:0] pinctl;   // 0xC1: [2:0] side-set pin, [3] release PINDIRS while halted, [4] input map on
  reg   [7:0] route;    // 0xC3: [1:0] PUSH channel, [2] PUSH to it, [3] PUSH to the RX buffer,
                        //       [5:4] PULL channel, [6] PULL from it, [7] PULL from the TX buffer
  localparam [23:0] IN_MAP_IDENTITY = 24'hFAC688;  // pin i reads pin i
  // Data memory buffers (0xC4 RXBUF, 0xC5 TXBUF): base, length (0: 2048), ring
  reg  [10:0] rx_base, rx_len, tx_base, tx_len;
  reg         rx_ring, tx_ring;
  // WRAP (0xC7): a non-jumping instruction at wrap_top goes on at wrap_bot
  reg         wrap_en;
  reg   [4:0] wrap_bot, wrap_top;
  // Timeout (AUX 0x76 limit {hi, lo}, 0x77 prescaler): see TMO
  reg  [15:0] tmo_lim;
  reg   [2:0] tmo_pre;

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
      mt_cfg    <= 6'd0;
      pinctl    <= 5'd1;   // side-set on pin 1
      in_map    <= IN_MAP_IDENTITY;
      route     <= 8'd0;
      rx_base   <= 11'd0;
      rx_len    <= 11'd0;
      rx_ring   <= 1'b0;
      tx_base   <= 11'd0;
      tx_len    <= 11'd0;
      tx_ring   <= 1'b0;
      wrap_en   <= 1'b0;
      wrap_bot  <= 5'd0;
      wrap_top  <= 5'd31;
      tmo_lim   <= 16'd0;
      tmo_pre   <= 3'd0;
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
        4'd4: mt_cfg    <= host_byte[5:0];
        4'd7: tmo_pre   <= host_byte[2:0];
        default: ;
      endcase
      if (haux && (host_arg == 4'd6) && host_pair) tmo_lim <= {host_hi, host_byte};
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
        CMD_SMCFG: case (host_arg)
          4'd0: if (host_idx == 5'd0) begin
            base      <= host_byte[2:0];
            home_bank <= {host_byte[6], host_byte[4:3]};
            txn       <= host_byte[5];
          end
          4'd1: if (host_idx == 5'd0) pinctl <= host_byte[4:0];
          4'd2: if (host_idx < 5'd3) in_map[8*host_idx[1:0] +: 8] <= host_byte;  // LSB first
          4'd3: if (host_idx == 5'd0) route <= host_byte;
          4'd4: case (host_idx)  // RXBUF: base {hi, lo}, then {ring, len[10:8]}, len[7:0]
            5'd0: rx_base[10:8] <= host_byte[2:0];
            5'd1: rx_base[7:0]  <= host_byte;
            5'd2: {rx_ring, rx_len[10:8]} <= {host_byte[7], host_byte[2:0]};
            5'd3: rx_len[7:0]   <= host_byte;
            default: ;
          endcase
          4'd5: case (host_idx)  // TXBUF: the same
            5'd0: tx_base[10:8] <= host_byte[2:0];
            5'd1: tx_base[7:0]  <= host_byte;
            5'd2: {tx_ring, tx_len[10:8]} <= {host_byte[7], host_byte[2:0]};
            5'd3: tx_len[7:0]   <= host_byte;
            default: ;
          endcase
          4'd7: begin            // WRAP: {enable, bottom}, top
            if (host_idx == 5'd0) {wrap_en, wrap_bot} <= {host_byte[7], host_byte[4:0]};
            if (host_idx == 5'd1) wrap_top <= host_byte[4:0];
          end
          default: ;
        endcase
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
  // even while the state machine is halted. It doesn't advance the PC. Each
  // state machine has an EXEC register of its own, with a valid bit
  // (exec_pending) that stays set until the instruction completes (a WAIT
  // run by EXEC keeps it until it releases). An EXEC that arrives while one is
  // pending is refused, not overwritten: spi_host_if flags it (EXEC replies).
  wire        host_exec = hdata && (host_op == CMD_EXEC) && (host_arg == 4'd0) && host_pair;
  wire        host_bank = hdata && (host_op == CMD_SMCFG) && (host_arg == 4'd0) &&
                          (host_idx == 5'd0);
  reg  [15:0] exec_reg;
  always @(posedge clk) begin
    if (host_exec && !exec_pending) exec_reg <= {host_hi, host_byte};
  end

  // Current instruction
  wire [15:0] instr_reg = exec_pending ? exec_reg : instr;

  // Common fields
  wire [2:0] opcode         = instr_reg[15:13];
  // [12:8] delay/side-set: [12] side-set enable, [11] side-set value for
  // pin 1 (uo_out[1]), [10:8] delay cycles after the instruction completes
  wire       side_en        = instr_reg[12];
  wire [2:0] side_pin       = pinctl[2:0];  // PINCTL (pin 1 after reset)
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
  // The TX FIFO stores in latches in the ASIC (FIFO_LATCH; IMEM_LATCH implies
  // it): its only writer is the SPI host, which holds tx_wdata for 64+ clocks
  // after each write.
`ifdef IMEM_LATCH
  `define FIFO_LATCH
`endif
`ifdef FIFO_LATCH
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
  // (an IMEM word not fetched yet holds the state machine back a cycle; EXEC
  // doesn't need one)
  wire       issue = (sm_exec || exec_pending) && !sm_rst && (delay_cnt == 4'd0) &&
                     (instr_ok || exec_pending) && !crc_hold;
  // PC after an instruction that doesn't jump (an EXEC leaves it alone). WRAP:
  // the word after wrap_top is wrap_bot (zero-overhead loops, as on RP2040).
  // The words one and two after pc are worked out side by side, from
  // registers only (pc, the WRAP setup), and exec_pending picks between them
  // last: the next-PC path into the IMEM address is the chip's slowest, so it
  // gets no WRAP compare after the exec_pending select.
  wire       at_top  = wrap_en && pc == wrap_top;           // pc + 1 wraps
  wire       at_top1 = wrap_en && pc + 5'd1 == wrap_top;    // pc + 2 wraps
  wire       bot_top = wrap_en && wrap_bot == wrap_top;     // a one-word loop
  wire [4:0] pc_seq1 = at_top ? wrap_bot : pc + 5'd1;
  wire [4:0] pc_seq2 = at_top  ? (bot_top ? wrap_bot : wrap_bot + 5'd1) :
                       at_top1 ? wrap_bot : pc + 5'd2;
  wire [4:0] pc_inc  = exec_pending ? pc : pc_seq1;
  wire [4:0] pc_skip = exec_pending ? pc_seq1 : pc_seq2;      // SKIP taken

  // Opcode 100 is PUSH / PULL with bit 4 clear (RP2040's encoding: bits 4:0
  // are 0). With bit 4 set it is an extension instruction, [7:5] the
  // operation and [3:0] its argument (see the data memory and timeout below):
  //   0 WAIT EDGE  [3] rising (else falling), [2:0] pin
  //   1 WAIT ANY   [1:0] 0 event flags, 1 pins high, 2 pins low, 3 block IRQ
  //                flags; [2] clear the flags that fired. Mask in X; X gets the hits
  //   2 TMO        [0] arm the timeout (else disarm); both clear T
  //   3 TIME16     {Y, X} = the timer (16 bits), which restarts
  //   4 MATCH      run the matcher on ISR without pushing; Z = a rule hit,
  //                C = a rule tripped; [0] then clear ISR
  //   5 LOAD       OSR ([1]: ISR) = dmem[{Y[2:0], X}]; [0] then {Y, X} += 1
  //   6 STORE      dmem[{Y[2:0], X}] = ISR ([1]: OSR); [0] then {Y, X} += 1
  //   7 PEEK       X / Y / ISR / OSR ([1:0]) = the next byte PULL would take,
  //                which stays; [2] don't wait if there is none
  wire       is_pp   = (opcode == 3'b100) && !instr_reg[4];
  wire       is_ext  = (opcode == 3'b100) &&  instr_reg[4];
  wire [2:0] ext_op  = instr_reg[7:5];
  wire [3:0] ext_arg = instr_reg[3:0];
  localparam [2:0] X_EDGE = 3'd0, X_ANY = 3'd1, X_TMO = 3'd2, X_TIME = 3'd3,
                   X_MATCH = 3'd4, X_LOAD = 3'd5, X_STORE = 3'd6, X_PEEK = 3'd7;
  wire       x_edge  = is_ext && ext_op == X_EDGE;
  wire       x_any   = is_ext && ext_op == X_ANY;
  wire       x_tmo   = is_ext && ext_op == X_TMO;
  wire       x_time  = is_ext && ext_op == X_TIME;
  wire       x_match = is_ext && ext_op == X_MATCH;
  wire       x_load  = is_ext && ext_op == X_LOAD;
  wire       x_store = is_ext && ext_op == X_STORE;
  wire       x_peek  = is_ext && ext_op == X_PEEK;

  // SET OSR, imm8 (SET destination 7) and SET FIFO, v (destination 6):
  //   v[0] RX commit  v[1] RX discard  v[2] TX commit  v[3] TX rewind
  //   v[4] TX flush: drop everything queued (transactions on or off)
  // (with transactions on, SMCFG[4]; see module fifo)
  wire set_osr  = (opcode == 3'b111) && (dest == 3'b111);
  wire set_fifo = issue && (opcode == 3'b111) && (dest == 3'b110);

  // ROUTE: PUSH into a byte channel instead of the RX FIFO, PULL from one
  // instead of the TX FIFO (event_bus). The program sees the channel as its
  // FIFO: full / empty, blocking and status reads included.
  // ROUTE bits 3 / 7 do the same with the state machine's buffers in the data
  // memory (see below), and win over a channel.
  wire       route_push_mem = route[3];
  wire       route_pull_mem = route[7];
  wire       route_push = route[2] && !route_push_mem;
  wire       route_pull = route[6] && !route_pull_mem;
  wire       rx_mem_full, pf_valid;
  wire [7:0] pf_data;
  wire       tx_empty, rx_full;  // what the program sees: its FIFO, channel or buffer
  assign     tx_empty   = route_pull_mem ? !pf_valid : route_pull ? ch_empty : tx_fifo_empty;
  assign     rx_full    = route_push_mem ? rx_mem_full : route_push ? ch_full : rx_fifo_full;
  wire [7:0] pull_data  = route_pull_mem ? pf_data : route_pull ? ch_rdata : tx_rdata;
  wire       pull_want  = issue && is_pp && push_pull_dir && !(flag_6 && !osr_empty);
  wire       push_want  = issue && is_pp && !push_pull_dir && !(flag_6 && !isr_full);
  assign     ch_pull_req = route_pull && pull_want;
  assign     ch_push_req = route_push && push_want;
  assign     ch_pull_ch  = route[5:4];
  assign     ch_push_ch  = route[1:0];
  assign     ch_push_data = isr;

  // SM FIFO side-effects are combinational so the FIFO updates on the same edge
  wire pull_do = pull_want && !tx_empty;
  wire push_do = push_want && !rx_full;

  wire       tx_wr_en = host_tx_wr;
  wire [7:0] tx_wdata = host_tx_wdata;
  wire       tx_rd_en = pull_do && !route_pull && !route_pull_mem;
  wire       rx_wr_en = push_do && !route_push && !route_push_mem;
  wire       pull_mem = pull_do && route_pull_mem;
  wire       push_mem = push_do && route_push_mem;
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
    .empty   (tx_fifo_empty),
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
    .full    (rx_fifo_full),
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
  // an instruction that uses the CRC (see crc_busy): OUT PINS / IN PINS with
  // the feed on, SET CRC, MOV from CRC_OK or CRC
  wire        crc_use   = ((opcode == 3'b011) && (dest == 3'b000) && crc_feed[0]) ||
                          ((opcode == 3'b010) && (src_high == 3'b000) && crc_feed[1]) ||
                          ((opcode == 3'b111) && (dest == 3'b011)) ||
                          ((opcode == 3'b101) && (dest != 3'b100) && (mov_op != 2'b11) &&
                           (mov_src == 3'b100 || mov_src == 3'b101));
  wire        crc_hold  = crc_busy && crc_use;
  wire        set_crc   = issue && (opcode == 3'b111) && (dest == 3'b011);
  wire        crc_out   = issue && (opcode == 3'b011) && (dest == 3'b000) && crc_feed[0];
  wire        crc_in    = issue && (opcode == 3'b010) && (src_high == 3'b000) && crc_feed[1];
  wire  [7:0] crc_bits_in = in_pins & in_mask;

  function [31:0] crc_step(input [31:0] c, input [31:0] poly, input d);
    crc_step = {c[30:0], 1'b0} ^ ((d ^ c[31]) ? poly : 32'd0);
  endfunction

  // Serial CRC datapath: one Galois step per clock. The first bit of a feed
  // is taken at once (so a 1-bit OUT / IN PINS, what the protocol programs
  // use, updates the CRC exactly as an 8-bit-wide datapath would); the rest of
  // a wider feed waits in crc_q and goes in one bit per clock after it. While
  // bits wait (crc_busy), an instruction that uses the CRC (a feed, SET CRC,
  // MOV from CRC or CRC_OK) holds, like a fetch that isn't ready: it doesn't
  // issue, so it adds a cycle per queued bit. CRC_PARALLEL builds the 8-bit
  // datapath instead (about 9k um^2 more per state machine), which never holds.
  wire [7:0] crc_seq;   // the feed's bits in CRC order: bit i goes in i-th
  // IN PINS takes the highest of its n bits first: left-align, then reverse
  wire [7:0] crc_in_al = crc_bits_in << (4'd8 - in_count);
  assign crc_seq = crc_out ? osr : {crc_in_al[0], crc_in_al[1], crc_in_al[2], crc_in_al[3],
                                    crc_in_al[4], crc_in_al[5], crc_in_al[6], crc_in_al[7]};
`ifdef CRC_PARALLEL
  wire        crc_busy = 1'b0;
  reg  [31:0] crc_fed;
  integer     ci;
  always @(*) begin
    crc_fed = crc;
    for (ci = 0; ci < 8; ci = ci + 1)
      if (ci < in_count) crc_fed = crc_step(crc_fed, crc_poly_n, crc_seq[ci]);
  end
  wire        crc_drain   = 1'b0;
  wire [31:0] crc_drained = crc;
`else
  reg   [6:0] crc_q;    // bits still to go in, next at bit 0
  reg   [2:0] crc_qn;   // ... how many
  wire        crc_busy    = crc_qn != 3'd0;
  wire [31:0] crc_fed     = crc_step(crc, crc_poly_n, crc_seq[0]);
  wire        crc_drain   = crc_busy;
  wire [31:0] crc_drained = crc_step(crc, crc_poly_n, crc_q[0]);
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      crc_q  <= 7'd0;
      crc_qn <= 3'd0;
    end else if (sm_rst) begin
      crc_q  <= 7'd0;
      crc_qn <= 3'd0;
    end else if (crc_out || crc_in) begin  // (only issues while not busy)
      crc_q  <= crc_seq[7:1];
      crc_qn <= in_count[2:0] - 3'd1;  // 8 bits: 7 wait
    end else if (crc_busy) begin
      crc_q  <= {1'b0, crc_q[6:1]};
      crc_qn <= crc_qn - 3'd1;
    end
  end
`endif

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
    end else if (crc_drain) begin
      crc <= crc_drained;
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
  // 65535 (it sticks there). IN TIMER, n (IN source 4) reads it, as 255 once
  // past 255, and restarts it with its prescaler, so each read gives the time
  // since the last one: with tmr_pre = 0, two IN TIMERs k cycles apart read k
  // (the count includes the reading cycle). TIME16 reads all 16 bits into
  // {Y, X} and restarts it the same way, for pulses longer than 255 counts.
  reg  [15:0] tmr;
  reg   [6:0] tmr_cnt;  // prescaler: cycles since the last read
  wire  [6:0] tmr_low   = 7'h7F >> (3'd7 - tmr_pre);  // the prescaler's low tmr_pre bits
  wire        tmr_tick  = (tmr_cnt & tmr_low) == tmr_low;
  wire [15:0] tmr_val16 = (tmr == 16'hFFFF) ? 16'hFFFF : tmr + {15'd0, tmr_tick && sm_exec};
  wire  [7:0] tmr_val   = (tmr_val16[15:8] != 8'd0) ? 8'hFF : tmr_val16[7:0];
  wire        tmr_read  = issue && (((opcode == 3'b010) && (src_high == 3'b100)) || x_time);
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      tmr     <= 16'd0;
      tmr_cnt <= 7'd0;
    end else if (sm_rst || tmr_read) begin
      tmr     <= 16'd0;
      tmr_cnt <= 7'd0;
    end else if (sm_exec) begin
      tmr     <= tmr_val16;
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
  // (MATCH runs the matcher on ISR the same way, without pushing it)
  wire        mt_ev    = (issue && is_pp && !push_pull_dir &&
                          !(flag_6 && !isr_full) && (!rx_full || !flag_5)) ||
                         (issue && x_match);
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
  // a trip sets block IRQ flag mt_cfg[1:0], or with mt_cfg[4] global event
  // flag {mt_cfg[5], mt_cfg[1:0]} (another block's state machine can wait on it)
  wire        mt_flag    = mt_tripped && mt_cfg[2];
  wire  [3:0] mt_irq     = (mt_flag && !mt_cfg[4]) ? (4'd1 << mt_cfg[1:0]) : 4'd0;
  wire  [7:0] mt_evbit      = (mt_flag &&  mt_cfg[4]) ? (8'd1 << {mt_cfg[5], mt_cfg[1:0]}) : 8'd0;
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
  // the flag == polarity: block IRQ flag index[1:0], or with index[4] set
  // global event flag index[2:0]; WAIT 1 IRQ then clears it, unless index[3]
  // (keep) is set. WAIT SYNC (source 3): stall at the barrier (event_bus)
  // until every state machine in the barrier mask is there.
  localparam [1:0] WAIT_IRQ = 2'd2, WAIT_SYNC = 2'd3;
  wire wait_gpio = sm_in[index[2:0]];
  wire irq_flag  = index[4] ? ev[index[2:0]] : irq[index[1:0]];
  wire wait_cond = (wait_src == WAIT_BIT)  ? (!wait_pol || bc_pending) :
                   (wait_src == WAIT_IRQ)  ? (irq_flag == wait_pol) :
                   (wait_src == WAIT_SYNC) ? sync_rel :
                                             (wait_gpio == wait_pol);
  wire wait_sync = issue && (opcode == 3'b001) && (wait_src == WAIT_SYNC);
  // A WAIT SYNC that times out (t_flag, below) leaves the barrier: its arrival
  // is withdrawn, as on a state machine reset
  assign sync_arrive = wait_sync && !sync_rel && !t_flag;
  assign sync_take   = wait_sync && sync_rel;
  assign sm_reset    = sm_rst || (wait_sync && !sync_rel && t_flag);

  // WAIT EDGE: stall until the pin goes to the polarity, from the other level
  // in the state machine cycle before. edge_last is the pins as the last state
  // machine cycle saw them (followed every clock while halted, so an edge
  // never comes from before the start).
  reg  [7:0] edge_last;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n)                   edge_last <= 8'd0;
    else if (sm_exec || !running) edge_last <= sm_in;
  end
  wire edge_cond = (sm_in[ext_arg[2:0]] == ext_arg[3]) && (edge_last[ext_arg[2:0]] != ext_arg[3]);

  // WAIT ANY: stall until any source bit in the mask X is set; then X = the
  // bits that were (with [2], event / IRQ flags among them are cleared, like
  // WAIT 1 IRQ). A timeout leaves X = 0.
  wire [7:0] any_src = (ext_arg[1:0] == 2'd0) ? ev :
                       (ext_arg[1:0] == 2'd1) ? sm_in :
                       (ext_arg[1:0] == 2'd2) ? ~sm_in : {4'd0, irq};
  wire [7:0] any_hit = any_src & x;
  wire       any_clr = issue && x_any && ext_arg[2] && (any_hit != 8'd0);
  wire [7:0] any_ev_clr  = (any_clr && ext_arg[1:0] == 2'd0) ? any_hit : 8'd0;
  wire [3:0] any_irq_clr = (any_clr && ext_arg[1:0] == 2'd3) ? any_hit[3:0] : 4'd0;

  // Timeout. TMO 1 arms it: tmo_cnt counts tmo_lim (AUX 0x76) ticks, one every
  // 2^tmo_pre (AUX 0x77) state machine cycles, and then sets T (t_flag). While
  // T is set, an instruction that would stall (any WAIT, a blocking PUSH /
  // PULL, WAIT EDGE / ANY, PEEK) gives up and goes on instead, without its
  // effect, so a program can't hang on a line that never moves; SKIP T / NT
  // branches on it. T stays set until the next TMO (TMO 0 disarms).
  reg        tmo_on, t_flag;
  reg [15:0] tmo_cnt;
  reg  [6:0] tmo_pc;
  wire [6:0] tmo_low  = 7'h7F >> (3'd7 - tmo_pre);
  wire       tmo_tick = sm_exec && ((tmo_pc & tmo_low) == tmo_low);
  wire       tmo_set  = issue && x_tmo;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      tmo_on <= 1'b0; t_flag <= 1'b0; tmo_cnt <= 16'd0; tmo_pc <= 7'd0;
    end else if (sm_rst) begin
      tmo_on <= 1'b0; t_flag <= 1'b0; tmo_cnt <= 16'd0; tmo_pc <= 7'd0;
    end else if (tmo_set) begin
      tmo_on  <= ext_arg[0];
      t_flag  <= 1'b0;
      tmo_cnt <= tmo_lim;
      tmo_pc  <= 7'd0;
    end else if (tmo_on && sm_exec) begin
      tmo_pc <= tmo_pc + 7'd1;
      if (tmo_tick) begin
        if (tmo_cnt <= 16'd1) begin  // tmo_lim ticks (0 counts as 1)
          tmo_on  <= 1'b0;
          t_flag  <= 1'b1;
          tmo_cnt <= 16'd0;
        end else
          tmo_cnt <= tmo_cnt - 16'd1;
      end
    end
  end

  // IRQ (bit 7 clear): set flag index[1:0], or clear it with bit 6 (Clr). Bit 5
  // (RP2040's Wait) is ignored: wait with WAIT 0 IRQ. A CTRL state machine
  // reset clears all four flags.
  // With bit 7 set the opcode is a subroutine call instead (one level, no stack):
  //   bit 6 clear: CALL address (in this bank): link <= the next {bank, pc}
  //   bit 6 set:   RET: jump to link
  // (index[4] set: global event flag index[2:0] instead)
  wire [3:0] irq_bit  = 4'd1 << index[1:0];
  wire [7:0] ev_bit   = 8'd1 << index[2:0];
  wire       irq_op   = issue && (opcode == 3'b110) && !instr_reg[7];
  wire       is_call  = instr_reg[7] && !flag_6;
  reg  [7:0] link;
  wire       irq_take = issue && (opcode == 3'b001) && (wait_src == WAIT_IRQ) && wait_pol &&
                        irq_flag && !index[3];
  wire       blk_set  = irq_op && !flag_6 && !index[4];
  wire       blk_clr  = ((irq_op && flag_6) || irq_take) && !index[4];
  assign irq_set = (blk_set ? irq_bit : 4'd0) | mt_irq;
  assign irq_clr = sm_rst ? 4'hF : (blk_clr ? irq_bit : 4'd0) | any_irq_clr;
  assign ev_set  = ((irq_op && !flag_6 && index[4]) ? ev_bit : 8'd0) | mt_evbit;
  assign ev_clr  = ((((irq_op && flag_6) || irq_take) && index[4]) ? ev_bit : 8'd0) | any_ev_clr;

  // Instructions that stall (re-execute next cycle without advancing). The
  // delay only starts once the instruction completes; side-set applies anyway.
  // ---- Data memory client ----
  // The shared data memory (dmem, 2048 bytes) takes one access a cycle from
  // the host or a state machine. Each state machine has one request, from
  // registered state only, in this order:
  //   1. its write buffer (one byte, from STORE or a PUSH to the RX buffer)
  //   2. LOAD's read
  //   3. the TX buffer's prefetch: the next byte a PULL takes, read ahead
  // A read returns one cycle after its grant (mem_rvalid), and only one is in
  // flight at a time.
  //
  // RX buffer (RXBUF): with ROUTE[3], PUSH writes ISR to rx_base + rx_cnt and
  // counts on; full at rx_len bytes, or in ring mode wrapping to the start
  // (rx_wrapped records that). TX buffer (TXBUF): with ROUTE[7], PULL takes
  // tx_base + tx_cnt; empty after tx_len bytes, or wrapping in ring mode (a
  // pattern that plays forever). Each keeps a mark, always on (like FIFO
  // transactions): SET FIFO RX commit / discard and TX commit / rewind / flush
  // act on the buffers as on the FIFOs. A buffer setup, CTRL FIFO flush or
  // state machine reset starts both counts and marks at 0.
  wire [11:0] rx_len12 = {rx_len == 11'd0, rx_len};  // 0 means 2048
  wire [11:0] tx_len12 = {tx_len == 11'd0, tx_len};
  reg  [11:0] rx_cnt, rx_mark, tx_cnt, tx_mark;
  reg         rx_wrapped;
  reg         wb_valid;
  reg  [10:0] wb_addr;
  reg   [7:0] wb_data;
  reg         pf_full, pf_bad;
  reg   [7:0] pf_q;
  reg         ld_pend, ld_valid, rd_is_ld;
  reg  [10:0] ld_addr;
  reg   [7:0] ld_data;

  wire        rx_setup = hdata && (host_op == CMD_SMCFG) && (host_arg == 4'd4) && (host_idx == 5'd3);
  wire        tx_setup = hdata && (host_op == CMD_SMCFG) && (host_arg == 4'd5) && (host_idx == 5'd3);
  wire        route_wr = hdata && (host_op == CMD_SMCFG) && (host_arg == 4'd3) && (host_idx == 5'd0);
  wire        buf_clr  = sm_rst || fifo_clr;
  wire        rx_commit  = set_fifo && set_data[0];
  wire        rx_discard = set_fifo && set_data[1];
  wire        tx_commit  = set_fifo && set_data[2];
  wire        tx_rewind  = set_fifo && set_data[3];
  wire        tx_flush   = set_fifo && set_data[4];
  // anything that moves the TX buffer other than a PULL drops the prefetch
  wire        tx_change  = buf_clr || tx_setup || route_wr || tx_rewind || tx_flush;

  assign      rx_mem_full = wb_valid || (!rx_ring && rx_cnt == rx_len12);
  wire        tx_avail    = tx_cnt != tx_len12;
  wire [10:0] rx_addr     = rx_base + rx_cnt[10:0];
  wire [10:0] tx_addr     = tx_base + tx_cnt[10:0];
  assign      pf_valid    = pf_full;
  assign      pf_data     = pf_q;

  wire        want_pf  = route_pull_mem && !pf_full && tx_avail;
  assign      mem_req   = wb_valid || (!mem_rvalid && (ld_pend || want_pf));
  assign      mem_we    = wb_valid;
  assign      mem_addr  = wb_valid ? wb_addr : ld_pend ? ld_addr : tx_addr;
  assign      mem_wdata = wb_data;
  wire        gnt_rd    = mem_gnt && !wb_valid;
  wire        ld_ret    = mem_rvalid && rd_is_ld && ld_pend;
  wire        pf_ret    = mem_rvalid && !rd_is_ld;

  // LOAD: the first issue latches the address and stalls; it completes when
  // the byte is back (taken the cycle it returns, or later from ld_data), for
  // the address it wants now. Any other instruction issuing drops a LOAD in
  // progress (a host EXEC or IMEM write can take the state machine away from
  // a stalled LOAD), so a byte read for one LOAD never completes another.
  // STORE completes at once into the write buffer, unless that is still full.
  wire [10:0] yx_addr    = {y[2:0], x};
  wire        ld_hit     = ld_addr == yx_addr;
  wire        ld_ready   = ld_hit && (ld_valid || ld_ret);
  wire  [7:0] ld_byte    = ld_valid ? ld_data : mem_rdata;
  wire        load_stall  = x_load && !ld_ready;
  wire        store_stall = x_store && wb_valid;
  wire        load_done  = issue && x_load && ld_ready;
  wire        ld_start   = issue && x_load && !ld_ready && !ld_pend;
  wire        ld_drop    = issue && !x_load;
  wire        store_do   = issue && x_store && !wb_valid;
  wire [15:0] yx_inc     = {y, x} + 16'd1;
  // TX: wrap in ring mode
  wire [11:0] rx_cnt_inc = (rx_ring && rx_cnt + 12'd1 == rx_len12) ? 12'd0 : rx_cnt + 12'd1;
  wire [11:0] tx_cnt_inc = (tx_ring && tx_cnt + 12'd1 == tx_len12) ? 12'd0 : tx_cnt + 12'd1;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rx_cnt <= 12'd0; rx_mark <= 12'd0; tx_cnt <= 12'd0; tx_mark <= 12'd0;
      rx_wrapped <= 1'b0;
      wb_valid <= 1'b0; wb_addr <= 11'd0; wb_data <= 8'd0;
      pf_full <= 1'b0; pf_bad <= 1'b0; pf_q <= 8'd0;
      ld_pend <= 1'b0; ld_valid <= 1'b0; rd_is_ld <= 1'b0; ld_addr <= 11'd0; ld_data <= 8'd0;
    end else begin
      // write buffer: drains when granted, fills from a PUSH or STORE (which
      // only happen while it is empty)
      if (mem_gnt && wb_valid) wb_valid <= 1'b0;
      if (push_mem) begin
        wb_valid <= 1'b1;
        wb_addr  <= rx_addr;
        wb_data  <= isr;
      end else if (store_do) begin
        wb_valid <= 1'b1;
        wb_addr  <= yx_addr;
        wb_data  <= ext_arg[1] ? osr : isr;
      end
      // RX buffer count and mark
      if (buf_clr || rx_setup) begin
        rx_cnt <= 12'd0; rx_mark <= 12'd0; rx_wrapped <= 1'b0;
      end else begin
        if (rx_discard)    rx_cnt <= rx_mark;
        else if (push_mem) begin
          rx_cnt <= rx_cnt_inc;
          if (rx_cnt_inc == 12'd0) rx_wrapped <= 1'b1;
        end
        if (rx_commit && !rx_discard) rx_mark <= push_mem ? rx_cnt_inc : rx_cnt;
      end
      // TX buffer count, mark and prefetch
      if (buf_clr || tx_setup) begin
        tx_cnt <= 12'd0; tx_mark <= 12'd0;
      end else begin
        if (tx_flush)       tx_cnt <= tx_len12;
        else if (tx_rewind) tx_cnt <= tx_mark;
        else if (pull_mem)  tx_cnt <= tx_cnt_inc;
        if (tx_flush)                       tx_mark <= tx_len12;
        else if (tx_commit && !tx_rewind)   tx_mark <= pull_mem ? tx_cnt_inc : tx_cnt;
      end
      if (gnt_rd) rd_is_ld <= ld_pend;
      pf_bad <= gnt_rd && !ld_pend && tx_change;  // a prefetch in flight is now stale
      if (tx_change || pull_mem) pf_full <= 1'b0;
      else if (pf_ret && !pf_bad) begin
        pf_full <= 1'b1;
        pf_q    <= mem_rdata;
      end
      // LOAD (a read returning for a dropped LOAD finds ld_pend clear: ignored)
      if (sm_rst || ld_drop) begin
        ld_pend <= 1'b0; ld_valid <= 1'b0;
      end else begin
        if (ld_start) begin
          ld_pend  <= 1'b1;
          ld_valid <= 1'b0;
          ld_addr  <= yx_addr;
        end
        if (ld_ret) begin
          ld_pend <= 1'b0;
          if (!load_done) begin
            ld_valid <= 1'b1;
            ld_data  <= mem_rdata;
          end
        end
        if (load_done) ld_valid <= 1'b0;
      end
    end
  end

  // DMASTAT (SMCFG 0xC6) reply: data byte i returns
  //   0 {rx_wrapped, T, 2'b0, rx_cnt[11:8]}  1 rx_cnt[7:0]  2 rx_mark[11:8]  3 rx_mark[7:0]
  //   4 tx_cnt[11:8]  5 tx_cnt[7:0]  6 tx_mark[11:8]  7 tx_mark[7:0]
  reg [7:0] cfg_q;
  always @(*) case (host_idx[2:0])
    3'd0: cfg_q = {rx_wrapped, t_flag, 2'b00, rx_cnt[11:8]};
    3'd1: cfg_q = rx_cnt[7:0];
    3'd2: cfg_q = {4'd0, rx_mark[11:8]};
    3'd3: cfg_q = rx_mark[7:0];
    3'd4: cfg_q = {4'd0, tx_cnt[11:8]};
    3'd5: cfg_q = tx_cnt[7:0];
    3'd6: cfg_q = {4'd0, tx_mark[11:8]};
    default: cfg_q = tx_mark[7:0];
  endcase
  assign cfg_rdata = cfg_q;

  wire wait_stall = (opcode == 3'b001) && !wait_cond;
  wire pull_stall = is_pp && push_pull_dir && !(flag_6 && !osr_empty)
                    && tx_empty && flag_5;
  wire push_stall = is_pp && !push_pull_dir && !(flag_6 && !isr_full)
                    && rx_full && flag_5;
  wire edge_stall = x_edge && !edge_cond;
  wire any_stall  = x_any && (any_hit == 8'd0);
  wire peek_stall = x_peek && tx_empty && !ext_arg[2];
  // With T set these give up instead of stalling (see the timeout). LOAD and
  // STORE only wait for the memory, a few cycles at most, so they never do.
  wire wait_like  = wait_stall || pull_stall || push_stall || edge_stall || any_stall || peek_stall;
  wire stall      = (wait_like && !t_flag) || load_stall || store_stall;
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

  // ALU (MOV destination 4): [4:2] operation, [1:0] operands.
  //   0 ADD  1 SUB  2 AND  3 OR  4 XOR  5 CMP (SUB, flags only)  6 INC  7 DEC
  //   binary: 0 X = X op Y   1 Y = Y op X   2 X = X op ISR   3 X = X op OSR
  //   INC / DEC: 0 X  1 Y  2 ISR  3 OSR (shift counts unchanged)
  // Every ALU operation sets the flags: Z (result 0) and C (ADD / INC: carry
  // out; SUB / CMP / DEC: no borrow, so d >= s; logic: 0). SKIP (IRQ encoding,
  // bits 7:5 = 111) tests them.
  localparam [2:0] ALU_ADD = 3'd0, ALU_SUB = 3'd1, ALU_AND = 3'd2, ALU_OR = 3'd3,
                   ALU_XOR = 3'd4, ALU_CMP = 3'd5, ALU_INC = 3'd6, ALU_DEC = 3'd7;
  wire [2:0] alu_op   = instr_reg[4:2];
  wire [1:0] alu_form = instr_reg[1:0];
  wire       alu_unary = alu_op[2] && alu_op[1];  // INC, DEC
  wire [7:0] alu_d = alu_unary ? ((alu_form == 2'd0) ? x : (alu_form == 2'd1) ? y :
                                  (alu_form == 2'd2) ? isr : osr)
                               : ((alu_form == 2'd1) ? y : x);
  wire [7:0] alu_s = alu_unary ? 8'd1 : (alu_form == 2'd0) ? y : (alu_form == 2'd1) ? x :
                                        (alu_form == 2'd2) ? isr : osr;
  wire       alu_sub = (alu_op == ALU_SUB) || (alu_op == ALU_CMP) || (alu_op == ALU_DEC);
  wire [8:0] alu_sum = {1'b0, alu_d} + {1'b0, alu_sub ? ~alu_s : alu_s} + {8'd0, alu_sub};
  wire [7:0] alu_res = (alu_op == ALU_AND) ? (alu_d & alu_s) :
                       (alu_op == ALU_OR)  ? (alu_d | alu_s) :
                       (alu_op == ALU_XOR) ? (alu_d ^ alu_s) : alu_sum[7:0];
  wire       alu_c   = (alu_op == ALU_AND || alu_op == ALU_OR || alu_op == ALU_XOR) ? 1'b0 :
                       alu_sum[8];
  wire       alu_do  = issue && (opcode == 3'b101) && (dest == 3'b100);
  reg        flag_z, flag_c;

  // SKIP cond (IRQ encoding with bits 7:5 = 111): skip the next instruction if
  //   0 Z  1 !Z  2 C (d >= s)  3 !C (d < s)  4 C && !Z (d > s)  5 !C || Z (d <= s)
  //   6 always  7 never
  //   with bit 3 set instead, the timeout: [0] clear: T (it ran out), set: !T
  wire       is_skip  = (opcode == 3'b110) && instr_reg[7] && instr_reg[6] && instr_reg[5];
  reg        skip_cond;
  always @(*) if (instr_reg[3]) skip_cond = instr_reg[0] ? !t_flag : t_flag;
  else case (instr_reg[2:0])
    3'd0: skip_cond = flag_z;
    3'd1: skip_cond = !flag_z;
    3'd2: skip_cond = flag_c;
    3'd3: skip_cond = !flag_c;
    3'd4: skip_cond = flag_c && !flag_z;
    3'd5: skip_cond = !flag_c || flag_z;
    3'd6: skip_cond = 1'b1;
    default: skip_cond = 1'b0;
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

  // Next PC and bank. A combinational block of its own because it is also the
  // IMEM read address: the instruction memory registers the word at
  // fetch_addr on the same edge the PC takes it, so the word is ready the
  // cycle the PC points at it (no fetch bubble).
  wire jmp_taken =
    (condition == 3'b000) ? 1'b1 :
    (condition == 3'b001) ? (x == 8'd0) :
    (condition == 3'b010) ? (x != 8'd0) :
    (condition == 3'b011) ? (y == 8'd0) :
    (condition == 3'b100) ? (y != 8'd0) :
    (condition == 3'b101) ? (x != y) :
    (condition == 3'b110) ? in_pins[0] :   // PIN0: pin 0 high (decoded while receiving)
                            in_pins[1];    // PIN1
  reg [4:0] pc_d;
  reg [2:0] bank_d;
  always @(*) begin
    pc_d   = pc;
    bank_d = bank;
    if (sm_rst) begin
      pc_d   = 5'd0;
      bank_d = home_bank;
    end else begin
      if (issue) begin
        if (stall)
          pc_d = pc;
        else case (opcode)
          3'b000: pc_d = jmp_taken ? address : pc_inc;                 // JMP
          3'b011: if (dest == 3'b101) begin                            // OUT PC
                    pc_d = osr[4:0] & in_mask[4:0];
                    if (in_count >= 4'd6) bank_d = osr[7:5] & in_mask[7:5];  // far jump
                  end else pc_d = pc_inc;
          3'b101: if (dest == 3'b101) {bank_d, pc_d} = mov_result;    // MOV PC: far jump
                  else pc_d = pc_inc;
          3'b110: if (!instr_reg[7]) pc_d = pc_inc;                    // IRQ
                  else if (is_call)  pc_d = address;                   // CALL
                  else if (is_skip)  pc_d = skip_cond ? pc_skip : pc_inc; // SKIP
                  else               {bank_d, pc_d} = link;            // RET
          default: pc_d = pc_inc;
        endcase
      end
      if (host_bank) bank_d = {host_byte[6], host_byte[4:3]};  // SMCFG wins
    end
  end
  assign fetch_addr = {bank_d, pc_d};

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      flag_z <= 1'b0;
      flag_c <= 1'b0;
    end else if (sm_rst) begin
      flag_z <= 1'b0;
      flag_c <= 1'b0;
    end else if (alu_do) begin
      flag_z <= alu_res == 8'd0;
      flag_c <= alu_c;
    end else if (issue && x_match) begin  // MATCH: Z = a rule hit, C = one tripped
      flag_z <= mt_hit != 4'd0;
      flag_c <= mt_tripped;
    end
  end

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      pc   <= 5'd0;
      bank <= BANK_RESET;
    end else begin
      pc   <= pc_d;
      bank <= bank_d;
    end
  end

  // MAIN FSM
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      osr       <= 0;
      isr       <= 0;
      x         <= 0;
      y         <= 0;
      pins_out  <= PINS_RESET;
      pins_oe   <= 0;
      osr_count <= 0;
      isr_count <= 0;
      delay_cnt <= 0;
      exec_pending <= 1'b0;
      link      <= 8'd0;
    end else if (sm_rst) begin
      // CTRL soft reset: same as rst_n for the SM, IMEM and SPI untouched
      exec_pending <= 1'b0;
      link      <= 8'd0;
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
      // EXECUTE (halted SM holds all state). The PC and bank: above.
      case (opcode)
        3'b000: begin  // JMP: X-- / Y-- when the decrementing jump is taken
          if (condition == 3'b010 && x != 8'd0) x <= x - 8'd1;
          if (condition == 3'b100 && y != 8'd0) y <= y - 8'd1;
        end

        3'b010: begin // IN
          case(src_high)
            3'b000: isr <= (isr << in_count) | (in_pins & in_mask);  // PINS
            3'b001: isr <= (isr << in_count) | (x & in_mask);        // X
            3'b010: isr <= (isr << in_count) | (y & in_mask);        // Y
            3'b011: isr <= (isr << in_count);                        // NULL (zeros)
            3'b100: isr <= (isr << in_count) | (tmr_val & in_mask);  // TIMER (and restart it)
            3'b101: isr <= (isr << in_count) | (rand_val & in_mask); // RAND
            3'b110: isr <= (isr << in_count) | (isr & in_mask);      // ISR
            3'b111: isr <= (isr << in_count) | (osr & in_mask);      // OSR
          endcase
          // widen the sum so 8+8 does not wrap in 4 bits
          if ({1'b0, isr_count} + in_count >= 5'd8)
            isr_count <= 4'd8;
          else
            isr_count <= isr_count + in_count;
        end

        3'b011: begin // OUT
          case(dest)
            3'b000: begin // PINS
              if (lc_tx) pins_out <= lc_pins_out;  // line coder
              else       pins_out <= (pins_out & ~in_mask) | (osr & in_mask);
            end
            3'b001: x       <= osr & in_mask;                          // X
            3'b010: y       <= osr & in_mask;                          // Y
            3'b100: pins_oe <= (pins_oe & ~in_mask) | (osr & in_mask);  // PINDIRS
            3'b110: isr     <= osr & in_mask;                          // ISR
            default: ;  // 3 NULL, 5 PC (above), 7 discard
          endcase
          osr <= osr >> in_count;
          // track OSR fill so PULL IfE works
          osr_count <= (osr_count > in_count) ? (osr_count - in_count) : 4'd0;
        end

        3'b100: if (is_pp) begin // PUSH/PULL (the stalls: above)
          if (push_pull_dir) begin // PULL
            if (!(flag_6 && !osr_empty) && !tx_empty) begin
              osr       <= pull_data;
              osr_count <= 4'd8;
            end
          end else begin // PUSH
            if (!(flag_6 && !isr_full) && !rx_full) begin
              isr       <= 8'h00;
              isr_count <= 4'd0;
            end
          end
        end else if (!stall) case (ext_op)  // extension instructions (see is_ext)
          X_ANY:   x <= any_hit;  // 0 if it timed out
          X_TIME:  {y, x} <= tmr_val16;
          X_MATCH: if (ext_arg[0]) begin
            isr       <= 8'h00;
            isr_count <= 4'd0;
          end
          X_LOAD: begin
            if (ext_arg[1]) begin
              isr       <= ld_byte;
              isr_count <= 4'd8;
            end else begin
              osr       <= ld_byte;
              osr_count <= 4'd8;
            end
            if (ext_arg[0]) {y, x} <= yx_inc;
          end
          X_STORE: if (ext_arg[0]) {y, x} <= yx_inc;
          X_PEEK: if (!tx_empty) case (ext_arg[1:0])
            2'd0: x <= pull_data;
            2'd1: y <= pull_data;
            2'd2: begin isr <= pull_data; isr_count <= 4'd8; end
            default: begin osr <= pull_data; osr_count <= 4'd8; end
          endcase
          default: ;  // WAIT EDGE: nothing; TMO: the timeout block
        endcase

        3'b101: begin //MOV
          case(dest)
            3'b000: pins_out <= mov_result;  // PINS
            3'b001: x <= mov_result;         // X
            3'b010: y <= mov_result;         // Y
            3'b110: isr <= mov_result;       // ISR
            3'b111: begin  // OSR (full: the next OUTs shift it out, PULL IfE waits)
              osr       <= mov_result;
              osr_count <= 4'd8;
            end
            3'b100: begin  // ALU
              if (alu_op != ALU_CMP) begin
                if (alu_unary) case (alu_form)
                  2'd0: x   <= alu_res;
                  2'd1: y   <= alu_res;
                  2'd2: isr <= alu_res;
                  default: osr <= alu_res;
                endcase
                else if (alu_form == 2'd1) y <= alu_res;
                else                       x <= alu_res;
              end
            end
            default: ;  // 3 FRAME (the matcher), 5 PC (above)
          endcase
        end

        3'b110: begin // IRQ: sets or clears a flag (irq_set / irq_clr above)
          if (instr_reg[7] && is_call) link <= {bank, pc_inc};  // CALL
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
        end

        default: ;  // WAIT: nothing but the PC
      endcase

      // Side-set drives pin 1 even if the instruction stalls, and wins over
      // the instruction's own write to that pin
      if (side_en)
        pins_out[side_pin] <= side_val;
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
    if (host_exec && !exec_pending)
      exec_pending <= 1'b1;
    end
  end



  // List all unused inputs to prevent warnings
  wire _unused = &{1'b0};

`ifdef FORMAL
  `include "pio_props.vh"
`endif

endmodule


// Chip-wide event bus, shared by all four state machines (both blocks) and the
// host:
//
// Event flags. Eight global flags ev[7:0], next to each block's four IRQ
// flags. A state machine sets or clears one with IRQ (index bit 4 set: global
// flag index[2:0]) and waits for one with WAIT IRQ; a matcher trip can set one
// (AUX 0x74); the host sets, clears and reads them (EVENT, 0x81). A set wins
// over a clear in the same cycle. Every state machine sees a flag on the same
// clock edge, so one SET can start several state machines in the same cycle
// (WAIT 1 IRQ with index bit 3 set leaves the flag set for the others).
//
// Barrier. WAIT SYNC (WAIT source 3) stalls a state machine until every state
// machine in the host's barrier mask (SYNC, 0x82) has reached a WAIT SYNC;
// then they all leave it on the same clock edge. An arrival is held (arrived)
// so a state machine on a slow clock divider can't miss the release; the
// release is held (released) until that state machine's WAIT SYNC takes it.
// A CTRL state machine reset drops its arrival and release.
//
// Byte channels. Four 4-byte FIFOs between state machines, so bytes go from
// one protocol to another without the host. ROUTE (SMCFG 0xC3) sends a state
// machine's PUSHes into a channel instead of its RX FIFO, and/or takes its
// PULLs from a channel instead of its TX FIFO, so the protocol programs run
// unchanged (UART RX -> channel 0 -> SPI controller TX). If two state machines
// push to (or pull from) one channel in the same cycle the lower-numbered one
// goes first; the other sees the channel full (empty) for that cycle. The host
// flushes channels and reads their state with CHAN (0x83).
module event_bus (
  input  wire        clk,
  input  wire        rst_n,
  // from each state machine k, packed at k * width
  input  wire [31:0] sm_ev_set,    // 8 per state machine
  input  wire [31:0] sm_ev_clr,
  input  wire  [3:0] sm_arrive,    // issued WAIT SYNC (and wasn't released yet)
  input  wire  [3:0] sm_take,      // WAIT SYNC took its release
  input  wire  [3:0] sm_reset,     // CTRL state machine reset
  input  wire  [3:0] push_req,     // a PUSH routed to a channel
  input  wire  [7:0] push_ch,      // 2 per state machine
  input  wire [31:0] push_data,
  input  wire  [3:0] pull_req,     // a PULL routed from a channel
  input  wire  [7:0] pull_ch,
  // host
  input  wire  [7:0] host_ev_set,
  input  wire  [7:0] host_ev_clr,
  input  wire  [3:0] sync_mask,
  input  wire  [3:0] ch_flush,
  output reg   [7:0] ev,
  output reg   [3:0] arrived,
  output reg   [3:0] released,
  output wire  [3:0] ch_full_k,    // per state machine: its push channel is full (or taken)
  output wire  [3:0] ch_empty_k,   // per state machine: its pull channel is empty (or taken)
  output wire [31:0] ch_rdata_k,   // per state machine: its pull channel's next byte
  output wire  [3:0] ch_full,      // per channel
  output wire  [3:0] ch_empty
);

  // ---- Event flags ----
  wire [7:0] set_all = sm_ev_set[7:0] | sm_ev_set[15:8] | sm_ev_set[23:16] | sm_ev_set[31:24] |
                       host_ev_set;
  wire [7:0] clr_all = sm_ev_clr[7:0] | sm_ev_clr[15:8] | sm_ev_clr[23:16] | sm_ev_clr[31:24] |
                       host_ev_clr;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) ev <= 8'd0;
    else        ev <= (ev & ~clr_all) | set_all;
  end

  // ---- Barrier ----
  wire go = (sync_mask != 4'd0) && ((arrived | ~sync_mask) == 4'hF);
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      arrived  <= 4'd0;
      released <= 4'd0;
    end else begin
      arrived  <= ((go ? arrived & ~sync_mask : arrived) | (sm_arrive & ~released)) & ~sm_reset;
      released <= ((go ? released | (arrived & sync_mask) : released) & ~sm_take) & ~sm_reset;
    end
  end

  // ---- Byte channels ----
  wire [3:0] fifo_full, fifo_empty;
  wire [7:0] fifo_rdata [0:3];
  reg  [3:0] ch_wr, ch_rd;
  reg  [7:0] ch_wdata [0:3];
  reg  [3:0] lost_push, lost_pull;  // a lower-numbered state machine took the channel
  reg  [3:0] took_w, took_r;        // channel already claimed this cycle
  integer k, c;
  always @(*) begin
    ch_wr = 4'd0; ch_rd = 4'd0; lost_push = 4'd0; lost_pull = 4'd0;
    took_w = 4'd0; took_r = 4'd0;
    for (c = 0; c < 4; c = c + 1) ch_wdata[c] = 8'd0;
    for (k = 0; k < 4; k = k + 1) begin
      if (push_req[k]) begin
        if (took_w[push_ch[2*k +: 2]]) lost_push[k] = 1'b1;
        else begin
          took_w[push_ch[2*k +: 2]]   = 1'b1;
          ch_wr[push_ch[2*k +: 2]]    = !fifo_full[push_ch[2*k +: 2]];
          ch_wdata[push_ch[2*k +: 2]] = push_data[8*k +: 8];
        end
      end
      if (pull_req[k]) begin
        if (took_r[pull_ch[2*k +: 2]]) lost_pull[k] = 1'b1;
        else begin
          took_r[pull_ch[2*k +: 2]] = 1'b1;
          ch_rd[pull_ch[2*k +: 2]]  = !fifo_empty[pull_ch[2*k +: 2]];
        end
      end
    end
  end

  genvar gc;
  generate
    for (gc = 0; gc < 4; gc = gc + 1) begin : chan
      fifo #(.DATA_WIDTH(8), .ADDR_WIDTH(2)) q (
        .clk(clk), .rst_n(rst_n), .clr(ch_flush[gc]),
        .wr_en(ch_wr[gc]), .rd_en(ch_rd[gc]), .data_in(ch_wdata[gc]), .data_out(fifo_rdata[gc]),
        .full(fifo_full[gc]), .empty(fifo_empty[gc]), .drained(),
        .rd_hold(1'b0), .rd_commit(1'b0), .rd_rewind(1'b0), .rd_flush(1'b0),
        .wr_hold(1'b0), .wr_commit(1'b0), .wr_discard(1'b0)
      );
      assign ch_full_k[gc]       = fifo_full[push_ch[2*gc +: 2]] || lost_push[gc];
      assign ch_empty_k[gc]      = fifo_empty[pull_ch[2*gc +: 2]] || lost_pull[gc];
      assign ch_rdata_k[8*gc +: 8] = fifo_rdata[pull_ch[2*gc +: 2]];
    end
  endgenerate
  assign ch_full  = fifo_full;
  assign ch_empty = fifo_empty;

endmodule


// Shared data memory: 2048 bytes, used by all four state machines (their
// RX / TX buffers, LOAD and STORE) and the host (MEM_ADDR / MEM_WRITE /
// MEM_READ, 0x84-0x86). The ASIC (DMEM_SRAM) keeps it in one IHP single-port
// SRAM macro, RM_IHPSG13_1P_1024x16: 1024 words of two bytes, a byte written
// through the bit mask and read by its lane. Otherwise it is a behavioural
// byte array with the same timing (simulation, FPGA); formal leaves the data
// free (any byte read back), which covers every possible content.
//
// One access a cycle. The host goes first; the state machines share the
// rest round robin, so each one waits at most three cycles. A read returns
// one cycle after its grant (rvalid).
//
// Host side: MEM_ADDR sets haddr. MEM_WRITE bytes go into a one-byte write
// buffer (written next cycle: the host goes first) at haddr, which counts
// on. MEM_READ returns hbuf, a copy of the byte at haddr fetched ahead, and
// counts on (mem_adv). hbuf is fetched again whenever haddr moves or anyone
// writes that byte, so it is never stale; the SPI host's 64+ clocks per byte
// leave plenty of time.
module dmem (
  input  wire        clk,
  input  wire        rst_n,
  input  wire  [3:0] req,       // per state machine k
  input  wire  [3:0] we,
  input  wire [43:0] addr,      // 11 bits per state machine
  input  wire [31:0] wdata,
  output wire  [3:0] gnt,
  output reg   [3:0] rvalid,
  output wire  [7:0] rdata,
  // host
  input  wire        host_data,
  input  wire  [3:0] host_op,
  input  wire  [3:0] host_arg,
  input  wire  [7:0] host_byte,
  input  wire  [7:0] host_hi,
  input  wire        host_pair,
  input  wire        mem_adv,   // MEM_READ took hbuf: on to the next byte
  output wire  [7:0] hbuf_out
);

  localparam [3:0] CMD_MEM = 4'h8;  // 0x84 MEM_ADDR, 0x85 MEM_WRITE (0x86 MEM_READ: spi_host_if)
  wire h_setaddr = host_data && (host_op == CMD_MEM) && (host_arg == 4'd4) && host_pair;
  wire h_write   = host_data && (host_op == CMD_MEM) && (host_arg == 4'd5);

  reg  [10:0] haddr;
  reg         hw_valid;
  reg  [10:0] hw_addr;
  reg   [7:0] hw_data;
  reg         hb_valid, hb_bad, h_rvalid;
  reg   [7:0] hbuf;
  assign hbuf_out = hbuf;

  // ---- Arbiter ----
  wire        h_req = hw_valid || (!hb_valid && !h_rvalid);
  reg   [1:0] rr;                       // the state machine that goes first
  wire  [7:0] rq2  = {req, req} >> rr;  // rq2[i]: state machine rr + i asks
  wire  [1:0] pick = rq2[0] ? 2'd0 : rq2[1] ? 2'd1 : rq2[2] ? 2'd2 : 2'd3;
  wire  [1:0] who  = rr + pick;
  wire        sm_go = !h_req && (req != 4'd0);
  assign gnt = sm_go ? (4'd1 << who) : 4'd0;

  wire        a_we   = h_req ? hw_valid : we[who];
  wire        a_re   = h_req ? !hw_valid : (sm_go && !we[who]);
  wire [10:0] a_addr = h_req ? (hw_valid ? hw_addr : haddr) : addr[11*who +: 11];
  wire  [7:0] a_din  = h_req ? hw_data : wdata[8*who +: 8];
  wire        a_wr   = a_we && (h_req || sm_go);

  // ---- Host pointer, write buffer and read-ahead ----
  wire        h_move = h_setaddr || h_write || mem_adv;
  // a write to the byte hbuf copies (from anyone) makes it stale too
  wire        h_inval = h_move || (a_wr && a_addr == haddr);
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rr <= 2'd0; rvalid <= 4'd0;
      haddr <= 11'd0; hw_valid <= 1'b0; hw_addr <= 11'd0; hw_data <= 8'd0;
      hb_valid <= 1'b0; hb_bad <= 1'b0; h_rvalid <= 1'b0; hbuf <= 8'd0;
    end else begin
      if (sm_go) rr <= who + 2'd1;
      rvalid   <= (sm_go && !we[who]) ? (4'd1 << who) : 4'd0;
      h_rvalid <= h_req && !hw_valid;
      hb_bad   <= h_req && !hw_valid && h_inval;
      if (h_req && hw_valid) hw_valid <= 1'b0;
      if (h_write) begin
        hw_valid <= 1'b1;
        hw_addr  <= haddr;
        hw_data  <= host_byte;
      end
      if (h_setaddr)                haddr <= {host_hi[2:0], host_byte};
      else if (h_write || mem_adv)  haddr <= haddr + 11'd1;
      if (h_inval) hb_valid <= 1'b0;
      else if (h_rvalid && !hb_bad) begin
        hb_valid <= 1'b1;
        hbuf     <= rdata;
      end
    end
  end

  // ---- Storage ----
`ifdef FORMAL
  (* anyseq *) reg [7:0] f_rdata;
  assign rdata = f_rdata;
  wire _unused_dmem = &{a_re, a_din, 1'b0};
`elsif DMEM_SRAM
  reg         lane;  // the byte the last read wants
  wire [15:0] dout;
  always @(posedge clk) if (a_re) lane <= a_addr[0];
  RM_IHPSG13_1P_1024x16_c2_bm_bist sram (
    .A_CLK(clk), .A_MEN(1'b1), .A_WEN(a_wr), .A_REN(a_re), .A_ADDR(a_addr[10:1]),
    .A_DIN({a_din, a_din}), .A_DLY(1'b1), .A_DOUT(dout),
    .A_BM(a_addr[0] ? 16'hFF00 : 16'h00FF),
    .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0), .A_BIST_WEN(1'b0),
    .A_BIST_REN(1'b0), .A_BIST_ADDR(10'd0), .A_BIST_DIN(16'd0), .A_BIST_BM(16'd0)
  );
  assign rdata = lane ? dout[15:8] : dout[7:0];
`else
  // Behavioural: registered read, held while not reading (the macro's timing)
  reg [7:0] mem [0:2047];
  reg [7:0] q;
  always @(posedge clk) begin
    if (a_wr) mem[a_addr] <= a_din;
    if (a_re) q <= mem[a_addr];
  end
  assign rdata = q;
`endif

endmodule


// Instruction fetch for one PIO block: 256 words (eight banks of 32), read by
// both state machines and written by the host.
//
// The ASIC (IMEM_SRAM) keeps them in one IHP dual-port SRAM macro,
// RM_IHPSG13_2P_256x16: port A feeds state machine 0 and port B state machine
// 1. An SRAM read is synchronous, so each state machine gives the address it
// runs next (fetch, its PC's D input) and the macro registers that word on the
// same edge the PC moves: the word is ready the cycle the PC points at it, no
// bubble. A port only reads when its state machine moves to a new address;
// otherwise it holds the word it shows and is free.
//
// Host writes (WRITE_IMEM) queue here (one word, for up to two banks: the
// selected state machines' home banks) and go out on a free port: one whose
// state machine stays on its word this cycle, and whose write can't collide
// with the other port reading that same word. A write that finds no free port
// for 8 cycles takes port A anyway; state machine 0 then loses its read and
// stalls one cycle (instr_ok low). That only happens while both state machines
// of the block run new words every cycle, at full speed, as the host writes
// their IMEM. A state machine showing a word that is overwritten re-reads it.
// The SPI host writes at most one word per 128 clocks, so the queue keeps up.
//
// Without IMEM_SRAM the same two ports are a behavioural model with the
// macro's timing (simulation, formal, FPGA). IMEM_LATCH instead builds 128
// words from latches, read combinationally at {bank, pc} (the previous ASIC
// implementation, kept for comparison; bank bit 2 is ignored).
module imem_fetch (
  input  wire        clk,
  input  wire        rst_n,
  input  wire  [7:0] fetch0,     // {bank, pc} each state machine runs next
  input  wire  [7:0] fetch1,
  input  wire  [7:0] cur0,       // {bank, pc} each state machine runs now
  input  wire  [7:0] cur1,
  input  wire  [7:0] wr_bank_we, // write imem[{bank, wr_addr}] for each bank set
  input  wire  [4:0] wr_addr,
  input  wire [15:0] wr_data,
  output wire [15:0] instr0,     // the word at cur0
  output wire [15:0] instr1,
  output wire        ok0,        // instr0 is valid (else the state machine waits)
  output wire        ok1
);

`ifdef IMEM_LATCH
  // Latches (half the area of flip-flops, and no hold multiplexer). A word's
  // latch is open for the clock cycle after its write strobe: the strobe goes
  // through one more flip-flop (bank_we_q, glitch-free), and the address and
  // data, which the SPI interface holds until the next write (128+ cycles
  // later), are stable from before the latch opens until after it closes.
  reg [3:0] bank_we_q;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) bank_we_q <= 4'd0;
    else        bank_we_q <= wr_bank_we[3:0] | wr_bank_we[7:4];
  end
  wire [16*128-1:0] imem_flat;
  genvar gw;
  generate
    for (gw = 0; gw < 128; gw = gw + 1) begin : word
      wire       open = bank_we_q[gw / 32] && (wr_addr == gw % 32);
      reg [15:0] q;
      /* verilator lint_off LATCH */
      always @(*) if (open) q = wr_data;
      /* verilator lint_on LATCH */
      assign imem_flat[16*gw +: 16] = q;
    end
  endgenerate
  assign instr0 = imem_flat[16*cur0[6:0] +: 16];
  assign instr1 = imem_flat[16*cur1[6:0] +: 16];
  assign ok0    = 1'b1;
  assign ok1    = 1'b1;
  wire _unused_fetch = &{fetch0, fetch1, cur0[7], cur1[7], 1'b0};
`else
  // ---- Write queue ----
  reg   [7:0] pend;        // banks still to write
  reg   [4:0] pend_addr;
  reg  [15:0] pend_data;
  reg   [2:0] pend_wait;   // cycles the oldest write has waited for a port
  wire  [2:0] wbank = pend[0] ? 3'd0 : pend[1] ? 3'd1 : pend[2] ? 3'd2 : pend[3] ? 3'd3 :
                      pend[4] ? 3'd4 : pend[5] ? 3'd5 : pend[6] ? 3'd6 : 3'd7;
  wire  [7:0] waddr = {wbank, pend_addr};
  wire        wany  = pend != 8'd0;
  wire        force_w = pend_wait == 3'd7;

  // ---- Ports ----
  reg   [7:0] sa0, sa1;    // the address each port's output shows
  reg         sv0, sv1;    // ... and it is still that word
  // a port reads when its state machine moves to a new word, and every cycle
  // in reset (so the reset word is ready when reset ends)
  wire        need0 = !rst_n || !(sv0 && sa0 == fetch0);
  wire        need1 = !rst_n || !(sv1 && sa1 == fetch1);
  wire        wA    = wany && ((!need0 && !(need1 && fetch1 == waddr)) || force_w);
  wire        wB    = wany && !wA && !need1 && !(need0 && fetch0 == waddr);
  // A port that writes the word it shows reads it back (write-through), so it
  // keeps showing the right word. A forced write's port reads nothing.
  wire        renA  = wA ? (waddr == sa0) : need0;
  wire        renB  = wB ? (waddr == sa1) : (need1 && !(wA && fetch1 == waddr));
  wire  [7:0] addrA = wA ? waddr : fetch0;
  wire  [7:0] addrB = wB ? waddr : fetch1;

  // Port state. No async reset: while rst_n is low both ports read the reset
  // address every cycle, so the first word is ready when reset ends.
  always @(posedge clk) begin
    if (!rst_n) begin
      sa0 <= fetch0; sv0 <= 1'b1;
      sa1 <= fetch1; sv1 <= 1'b1;
    end else begin
      if (renA && !wA)          begin sa0 <= fetch0; sv0 <= 1'b1; end
      else if (wB && sa0 == waddr) sv0 <= 1'b0;   // overwritten through the other port
      if (renB && !wB)          begin sa1 <= fetch1; sv1 <= 1'b1; end
      else if (wA && sa1 == waddr) sv1 <= 1'b0;
    end
  end

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      pend      <= 8'd0;
      pend_wait <= 3'd0;
    end else begin
      pend      <= (pend & ~((wA || wB) ? (8'd1 << wbank) : 8'd0)) | wr_bank_we;
      pend_wait <= (wany && !(wA || wB) && !force_w) ? pend_wait + 3'd1 : 3'd0;
    end
  end
  always @(posedge clk) begin
    if (wr_bank_we != 8'd0) begin
      pend_addr <= wr_addr;
      pend_data <= wr_data;
    end
  end

  wire [15:0] doutA, doutB;
`ifdef IMEM_SRAM
  RM_IHPSG13_2P_256x16_c2_bm_bist sram (
    .A_CLK(clk), .A_MEN(1'b1), .A_WEN(wA), .A_REN(renA), .A_ADDR(addrA), .A_DIN(pend_data),
    .A_DLY(1'b1), .A_DOUT(doutA), .A_BM(16'hFFFF),
    .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0), .A_BIST_WEN(1'b0),
    .A_BIST_REN(1'b0), .A_BIST_ADDR(8'd0), .A_BIST_DIN(16'd0), .A_BIST_BM(16'd0),
    .B_CLK(clk), .B_MEN(1'b1), .B_WEN(wB), .B_REN(renB), .B_ADDR(addrB), .B_DIN(pend_data),
    .B_DLY(1'b1), .B_DOUT(doutB), .B_BM(16'hFFFF),
    .B_BIST_CLK(1'b0), .B_BIST_EN(1'b0), .B_BIST_MEN(1'b0), .B_BIST_WEN(1'b0),
    .B_BIST_REN(1'b0), .B_BIST_ADDR(8'd0), .B_BIST_DIN(16'd0), .B_BIST_BM(16'd0)
  );
`else
  // Behavioural dual-port RAM with the macro's timing: a port registers the
  // word it reads, holds it while not reading, and a write that also reads
  // returns the new word.
  reg [15:0] mem [0:255];
  reg [15:0] qA, qB;
  always @(posedge clk) begin
    if (wA) mem[addrA] <= pend_data;
    if (wB) mem[addrB] <= pend_data;
    if (renA) qA <= wA ? pend_data : mem[addrA];
    if (renB) qB <= wB ? pend_data : mem[addrB];
  end
  assign doutA = qA;
  assign doutB = qB;
`endif
  assign instr0 = doutA;
  assign instr1 = doutB;
  assign ok0    = sv0 && sa0 == cur0;
  assign ok1    = sv1 && sa1 == cur1;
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
//                     mt_seen); 5 readback only; 6 timeout {hi, lo}; 7 timeout prescaler;
//                     8-B rule s-8: value, mask, {en, -, trip, chain, pos}.
//                     Each data byte returns {mt_seen, mt_hits} (see pio_sm)
//   0x80  PINCFG      {pin3, pin2, pin1, pin0} pad modes, 2 bits each (see above)
//   0x81  EVENT       {set, clear}: global event flags to set, then to clear (a set wins);
//                     each data byte returns the flags (event_bus)
//   0x82  SYNC        1 byte: the barrier mask (bit k: SM k takes part in WAIT SYNC);
//                     returns {released[3:0], arrived[3:0]}
//   0x83  CHAN        1 byte: byte channels to flush (bit c: channel c); returns
//                     {full[3:0], empty[3:0]} of the four channels
//   0x84  MEM_ADDR    {hi, lo}: the host's data memory address (11 bits)
//   0x85  MEM_WRITE   data bytes into the data memory at the address, which counts on
//   0x86  MEM_READ    each data byte returns the data memory byte at the address,
//                     which counts on (dmem)
//   0xB0  LINECFG*    2 bytes: line coder setup bits 7:0, then 11:8
//   0xAs  CRC*        4 bytes, MSB first: s = 0 polynomial, 1 start value, 2 check value
//                     (setup B: s = 4-6, 2 bytes); one setup per block, no reset
//   0x9p  BITCLK*     p = {resync enable, resync pin}, then optional {hi, lo}: the bit
//                     clock period in quarter state machine cycles (default 40)
//   0xC0  SMCFG*      1 byte: [2:0] pin base, [6,4:3] IMEM bank, [5] FIFO transactions
//   0xC1  PINCTL*     1 byte: [2:0] side-set pin (default 1), [3] release PINDIRS while
//                     halted, [4] input map on (else the pin base rotates the inputs)
//   0xC2  INMAP*      3 bytes, LSB first: state machine pin i reads physical pin
//                     map[3i+2:3i] (with PINCTL[4]; default identity)
//   0xC3  ROUTE*      1 byte: [1:0] channel, [2] PUSH goes to it instead of the RX FIFO;
//                     [5:4] channel, [6] PULL comes from it instead of the TX FIFO;
//                     [3] PUSH goes to the RX buffer, [7] PULL from the TX buffer
//   0xC4  RXBUF*      4 bytes: base {hi, lo}, then {ring, -, len[10:8]}, len[7:0]
//                     (length 0: 2048); restarts the buffer (pio_sm, data memory)
//   0xC5  TXBUF*      the same for the TX buffer
//   0xC6  DMASTAT     data byte i returns the buffers' counts and marks (pio_sm)
//   0xC7  WRAP*       2 bytes: {enable, -, -, bottom[4:0]}, top[4:0]
//   0xD0  OWNER       1 or 2 bytes: physical pin k is driven by state machine
//                     {second[k], first[k]} (default 0: SM0); one byte clears the second
//   0xEm  SELECT      m[k] SM k: the state machines * commands go to; a following
//                     byte returns the IRQ flags {block 1, block 0}
//   0xF0  EXEC*       {hi, lo}: the state machine runs this instruction once, next
//                     (even while halted), without advancing its PC. Each state
//                     machine has its own EXEC register; one still pending refuses
//                     a new EXEC (the word is dropped, exec_rej records it). Every
//                     data byte returns {refused[3:0], pending[3:0]} (all four)
//   0xF1  EXEC_STATUS each data byte returns {refused[3:0], pending[3:0]}, then
//                     clears the refused flags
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
  input  wire  [7:0] cfg_rdata,  // DMASTAT readback of the state machine STATUS reads
  input  wire  [7:0] mem_rdata,  // MEM_READ: the data memory byte at the host's address
  output reg         mem_adv,    // MEM_READ took it: on to the next byte
  output reg         imem_we,
  output reg   [4:0] imem_addr,
  output reg  [15:0] imem_wdata,
  output reg         tx_wr_en,
  output reg   [7:0] tx_wdata,   // held until the next WRITE_TX byte (the TX FIFO's latches need it)
  input  wire  [3:0] exec_pend,  // each state machine's EXEC register is full
  output reg         rx_rd_en,
  output reg   [3:0] sel,
  input  wire  [7:0] irq,
  output reg   [7:0] pincfg,
  // Event bus (event_bus): EVENT 0x81, SYNC 0x82, CHAN 0x83
  input  wire  [7:0] ev,
  input  wire  [3:0] sync_arrived,
  input  wire  [3:0] sync_released,
  input  wire  [3:0] ch_full,
  input  wire  [3:0] ch_empty,
  output reg   [7:0] ev_set,     // one-shot
  output reg   [7:0] ev_clr,     // one-shot
  output reg   [3:0] sync_mask,
  output reg   [3:0] ch_flush,   // one-shot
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
  localparam CMD_SMCFG      = 4'hC;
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
  reg       mem_slot;   // tx_shift holds a MEM_READ byte not yet clocked out
  reg       tx_ovf;
  reg       rx_udf;
  reg [3:0] cmd_arg;    // low nibble of the command byte
  reg [4:0] didx;       // data bytes so far in this transaction (saturates)


  wire [7:0] rx_byte   = {rx_shift[6:0], mosi_q[1]};
  wire       byte_done = cs_active && sck_rise && (bit_cnt == 3'd7);

  // Commands with {hi, lo} pairs: WRITE_IMEM, BITCLK, CLKDIV, EXEC, AUX seed
  // (0x70) and timeout (0x76), MEM_ADDR (0x84)
  wire       paired    = (cmd_op == CMD_WRITE_IMEM) || (cmd_op == CMD_WRITE_IMEM_HI) ||
                         (cmd_op == CMD_BITCLK) || (cmd_op == CMD_CLKDIV) ||
                         (cmd_op == CMD_EXEC) ||
                         (cmd_op == CMD_AUX && (cmd_arg == 4'd0 || cmd_arg == 4'd6)) ||
                         (cmd_op == CMD_PINCFG && cmd_arg == 4'd4);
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

  // EXEC handshake. Each state machine takes an EXEC pair into its own EXEC
  // register unless one is still pending there; exec_rej records the refusals
  // (sticky, per state machine) until the host reads them with EXEC_STATUS.
  reg  [3:0] exec_rej;
  wire       exec_pair = host_data && cmd_op == CMD_EXEC && cmd_arg == 4'd0 && hi_valid;
  wire [7:0] exec_reply = {exec_rej, exec_pend};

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
      mem_slot      <= 0;
      mem_adv       <= 0;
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
      exec_rej      <= 4'd0;
      ev_set        <= 8'd0;
      ev_clr        <= 8'd0;
      sync_mask     <= 4'd0;
      ch_flush      <= 4'd0;
      pincfg        <= PINCFG_RESET;
      owner_lo      <= 8'h00;
      owner_hi      <= 8'h00;
    end else begin
      sck_q  <= {sck_q[1:0], sck};
      cs_q   <= {cs_q[1:0], cs_n};
      mosi_q <= {mosi_q[0], mosi};

      if (exec_pair) exec_rej <= exec_rej | (sel & exec_pend);

      // Strobes are one-shot
      ev_set   <= 8'd0;
      ev_clr   <= 8'd0;
      ch_flush <= 4'd0;
      imem_we  <= 1'b0;
      tx_wr_en <= 1'b0;
      rx_rd_en <= 1'b0;
      mem_adv  <= 1'b0;

      if (!cs_active) begin
        bit_cnt   <= 0;
        have_cmd  <= 0;
        hi_valid  <= 0;
        load_next <= 0;
        rx_slot   <= 0;
        mem_slot  <= 0;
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
          if (mem_slot) begin  // the same for a MEM_READ byte
            mem_adv  <= 1'b1;
            mem_slot <= 1'b0;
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
              CMD_PINCFG: if (didx == 5'd0) case (cmd_arg)
                4'd0: pincfg    <= rx_byte;
                4'd1: ev_set    <= rx_byte;        // EVENT: set, then clear
                4'd2: sync_mask <= rx_byte[3:0];   // SYNC
                4'd3: ch_flush  <= rx_byte[3:0];   // CHAN
                default: ;
              endcase else if (didx == 5'd1 && cmd_arg == 4'd1) ev_clr <= rx_byte;
              CMD_OWNER: if (cmd_arg == 4'd0) begin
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
            end else if (have_cmd && cmd_op == CMD_PINCFG && cmd_arg == 4'd6) begin
              tx_shift <= mem_rdata;  // MEM_READ
              mem_slot <= 1'b1;
            end else if (have_cmd && cmd_op == CMD_SMCFG && cmd_arg == 4'd6) begin
              tx_shift <= cfg_rdata;  // DMASTAT
            end else if (have_cmd && cmd_op == CMD_PINCFG) begin
              tx_shift <= (cmd_arg == 4'd1) ? ev :
                          (cmd_arg == 4'd2) ? {sync_released, sync_arrived} :
                          (cmd_arg == 4'd3) ? {ch_full, ch_empty} : 8'h00;
            end else if (have_cmd && cmd_op == CMD_EXEC) begin
              // {refused, pending} per state machine; EXEC_STATUS (0xF1) then
              // clears the refusals it has reported
              tx_shift <= exec_reply;
              if (cmd_arg == 4'd1) exec_rej <= 4'd0;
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
