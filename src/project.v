/*
 * Copyright (c) 2026 Ryan Neil Alumkal
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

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

  reg [4:0] pc;  // 32-word IMEM: jump targets use all 5 address bits
  reg [7:0] osr;
  reg [7:0] isr;
  reg [7:0] x;
  reg [7:0] y;
  reg [3:0] osr_count;
  wire      osr_empty = (osr_count == 0);
  reg [3:0] isr_count;
  wire      isr_full  = (isr_count == 4'd8);

  reg [15:0] instruction_memory [0:31];  // 16-bit, 32-word instruction memory

  // Host control, all driven by spi_host_if. running is a level set by CTRL;
  // the SM executes while it is high, or for one cycle on a step pulse.
  wire        running;
  wire        sm_step;
  wire        sm_rst;
  wire        fifo_clr;
  wire        sm_exec = running || sm_step;
  wire        host_imem_we;
  wire  [4:0] host_imem_addr;
  wire [15:0] host_imem_wdata;

  // IMEM write port: no reset, so a program survives rst_n.
  // Writes are allowed while running (like RP2040 PIO).
  wire        imem_we;
  wire  [4:0] imem_addr;
  wire [15:0] imem_wdata;
`ifdef FORMAL
  // Formal: the solver may write any word to any address on any cycle. That is
  // a superset of what the SPI host can do, so properties must hold for ANY
  // program, including one rewritten while running.
  (* anyseq *) reg        f_imem_we;
  (* anyseq *) reg  [4:0] f_imem_addr;
  (* anyseq *) reg [15:0] f_imem_wdata;
  assign imem_we    = f_imem_we;
  assign imem_addr  = f_imem_addr;
  assign imem_wdata = f_imem_wdata;
`else
  assign imem_we    = host_imem_we;
  assign imem_addr  = host_imem_addr;
  assign imem_wdata = host_imem_wdata;
`endif

  always @(posedge clk) begin
    if (imem_we)
      instruction_memory[imem_addr] <= imem_wdata;
  end

  // Current instruction
  wire [15:0] instr_reg = instruction_memory[pc];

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

  reg [7:0] pins_out;
  // PINDIRS register. uo_out has no output enable, so bits 7:1 are internal
  // state only. Bit 0 turns SM pin 0 into an open-drain line on uio[7]:
  // pins_out[0] = 0 pulls it low, 1 releases it, and reads of pin 0 return
  // the line's real level, so one pin can both transmit and receive.
  reg [7:0] pins_oe;

  // Pins reset high: the idle level of UART TX, SPI CS_N, I2C SCL and a
  // released open-drain SDA. Applied on rst_n and on a CTRL soft reset.
  localparam [7:0] PINS_RESET = 8'hFF;

  wire       od_en    = pins_oe[0];
  wire       od_drive = od_en && !pins_out[0];  // uio[7] output enable (drives 0)

  // 2-flop synchronizers on the state machine inputs, which usually come from
  // another clock domain. Inputs reach the state machine 2 cycles late.
  reg  [7:0] ui_meta, ui_sync;
  reg        sda_meta, sda_sync;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ui_meta  <= 8'h00;
      ui_sync  <= 8'h00;
      sda_meta <= 1'b1;
      sda_sync <= 1'b1;
    end else begin
      ui_meta  <= ui_in;
      ui_sync  <= ui_meta;
      sda_meta <= uio_in[7];
      sda_sync <= sda_meta;
    end
  end

  // State machine input pins (WAIT, IN PINS, MOV PINS)
  wire [7:0] sm_in    = {ui_sync[7:1], od_en ? sda_sync : ui_sync[0]};

  // TX FIFO: host (SPI) writes, SM (PULL) reads into OSR
  // RX FIFO: SM (PUSH) writes from ISR, host (SPI) reads
  // Host strobes are one-cycle pulses from spi_host_if.
  wire [7:0] host_tx_wdata;
  wire       host_tx_wr_en;
  wire       host_rx_rd_en;

  wire [7:0] tx_rdata;
  wire       tx_full;
  wire       tx_empty;
  wire [7:0] rx_rdata;
  wire       rx_full;
  wire       rx_empty;
  wire       rx_not_empty = !rx_empty;

  // Delay counter: while nonzero the SM idles (counting down) instead of
  // fetching. An instruction issues when the SM runs and no delay is pending.
  reg  [2:0] delay_cnt;
  wire       issue = sm_exec && !sm_rst && (delay_cnt == 3'd0);

  // SM FIFO side-effects are combinational so the FIFO updates on the same edge
  wire pull_do = issue && (opcode == 3'b100) && push_pull_dir
                 && !(flag_6 && !osr_empty) && !tx_empty;
  wire push_do = issue && (opcode == 3'b100) && !push_pull_dir
                 && !(flag_6 && !isr_full) && !rx_full;

  wire       tx_wr_en = host_tx_wr_en;
  wire [7:0] tx_wdata = host_tx_wdata;
  wire       tx_rd_en = pull_do;
  wire       rx_wr_en = push_do;
  wire [7:0] rx_wdata = isr;
  wire       rx_rd_en = host_rx_rd_en;

  fifo #(.DATA_WIDTH(8), .ADDR_WIDTH(2)) tx_fifo (
    .clk     (clk),
    .rst_n   (rst_n),
    .clr     (fifo_clr),
    .wr_en   (tx_wr_en),
    .rd_en   (tx_rd_en),
    .data_in (tx_wdata),
    .data_out(tx_rdata),
    .full    (tx_full),
    .empty   (tx_empty)
  );

  fifo #(.DATA_WIDTH(8), .ADDR_WIDTH(2)) rx_fifo (
    .clk     (clk),
    .rst_n   (rst_n),
    .clr     (fifo_clr),
    .wr_en   (rx_wr_en),
    .rd_en   (rx_rd_en),
    .data_in (rx_wdata),
    .data_out(rx_rdata),
    .full    (rx_full),
    .empty   (rx_empty)
  );

  // ui_in  = state machine input pins (WAIT, IN, MOV)
  // uo_out = state machine output pins (SET, OUT, MOV); SET only reaches uo_out[4:0]
  //
  // uio = host interface, laid out as a standard SPI Pmod, plus one open-drain
  // state machine pin:
  //   uio[0] in  cs_n         uio[4] out tx_full
  //   uio[1] in  mosi         uio[5] out rx_not_empty
  //   uio[2] out miso         uio[6] out running
  //   uio[3] in  sck          uio[7] i/o SM pin 0, open drain when PINDIRS[0]=1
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
    .tx_full   (tx_full),
    .tx_empty  (tx_empty),
    .rx_full   (rx_full),
    .rx_empty  (rx_empty),
    .rx_rdata  (rx_rdata),
    .imem_we   (host_imem_we),
    .imem_addr (host_imem_addr),
    .imem_wdata(host_imem_wdata),
    .tx_wr_en  (host_tx_wr_en),
    .tx_wdata  (host_tx_wdata),
    .rx_rd_en  (host_rx_rd_en),
    .running   (running),
    .sm_step   (sm_step),
    .sm_rst    (sm_rst),
    .fifo_clr  (fifo_clr)
  );

  assign uo_out  = pins_out;
  assign uio_out = {1'b0, running, rx_not_empty, tx_full, 1'b0, spi_miso, 2'b00};
  assign uio_oe  = {od_drive, 7'b111_0100};

  // WAIT GPIO: stall until pin[index] == polarity
  wire wait_gpio = sm_in[index[2:0]];
  wire wait_cond = (wait_gpio == wait_pol);

  // Instructions that stall (re-execute next cycle without advancing). The
  // delay only starts once the instruction completes; side-set applies anyway.
  wire wait_stall = (opcode == 3'b001) && !wait_cond;
  wire pull_stall = (opcode == 3'b100) && push_pull_dir && !(flag_6 && !osr_empty)
                    && tx_empty && flag_5;
  wire push_stall = (opcode == 3'b100) && !push_pull_dir && !(flag_6 && !isr_full)
                    && rx_full && flag_5;
  wire stall      = wait_stall || pull_stall || push_stall;

  //MOV INSTRUCTION
  wire [7:0] mov_src_val =
    (mov_src == 3'b000) ? sm_in :
    (mov_src == 3'b001) ? x     :
    (mov_src == 3'b010) ? y     :
    (mov_src == 3'b011) ? 8'h00 :
    (mov_src == 3'b110) ? isr   :
    (mov_src == 3'b111) ? osr   : 8'h00;  // reserved + STATUS → 0

  wire [7:0] mov_bitrev = {mov_src_val[0], mov_src_val[1], mov_src_val[2], mov_src_val[3],
                          mov_src_val[4], mov_src_val[5], mov_src_val[6], mov_src_val[7]};

  wire [7:0] mov_result =
      (mov_op == 2'b01) ? ~mov_src_val :
      (mov_op == 2'b10) ? mov_bitrev   :
                          mov_src_val;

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
    end else if (sm_rst) begin
      // CTRL soft reset: same as rst_n for the SM, IMEM and SPI untouched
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
    end else if (sm_exec && delay_cnt != 3'd0) begin
      // Delay cycles after the previous instruction: count down, hold state
      delay_cnt <= delay_cnt - 3'd1;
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
              else    pc <= pc + 1;
            end
            3'b010: begin
              if (x != 0) begin
                pc <= address;
                x  <= x - 1;
              end else begin
                pc <= pc + 1;
              end
            end
            3'b011: begin
              if (y == 0) pc <= address;
              else    pc <= pc + 1;
            end
            3'b100: begin
              if (y != 0) begin
                pc <= address;
                y  <= y - 1;
              end else begin
                pc <= pc + 1;
              end
            end
            3'b101: begin
              if (x != y) pc <= address;
              else        pc <= pc + 1;
            end
            3'b110: begin  // PIN0: jump if pin 0 is high
              if (sm_in[0]) pc <= address;
              else          pc <= pc + 1;
            end
            3'b111: begin  // PIN1: jump if pin 1 is high
              if (sm_in[1]) pc <= address;
              else          pc <= pc + 1;
            end
          endcase
        end

        3'b001: begin  // WAIT
          if (wait_cond)
            pc <= pc + 1;
        end

        3'b010: begin // IN
          case(src_high) 
            3'b000: begin //PINS
              isr <= (isr << in_count) | (sm_in & in_mask);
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
            3'b100: begin //reserved
            end
            3'b101: begin //reserved
            end
            3'b110: begin //ISR
              isr <= (isr << in_count) | (isr & in_mask);
            end
            3'b111: begin //OSR
              isr <= (isr << in_count) | (osr & in_mask);
            end
          endcase
          // reserved sources do not change the shift count
          // widen the sum so 8+8 does not wrap in 4 bits
          if (src_high != 3'b100 && src_high != 3'b101) begin
            if ({1'b0, isr_count} + in_count >= 5'd8)
              isr_count <= 4'd8;
            else
              isr_count <= isr_count + in_count;
          end
          pc <= pc + 1;
        end

        3'b011: begin // OUT
          case(dest) 
              3'b000: begin //PINS(pin_out)
                pins_out  <= (pins_out & ~in_mask) | (osr & in_mask);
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
              3'b101: begin //PC (computed jump)
                pc       <= osr[4:0] & in_mask[4:0];
              end
              3'b110: begin //ISR
                isr      <= osr & in_mask; 
              end
              3'b111: begin //EXEC (skip)
              end
            endcase
            if (dest != 3'b101) pc <= pc + 1;
            osr <= osr >> in_count;
            // track OSR fill so PULL IfE works
            osr_count <= (osr_count > in_count) ? (osr_count - in_count) : 4'd0;
        end

        3'b100: begin // PUSH/PULL
          if (push_pull_dir) begin // PULL
            if (flag_6 && !osr_empty) begin
              pc <= pc + 1;
            end else if (tx_empty) begin
              if (!flag_5) pc <= pc + 1;
            end else begin
              osr       <= tx_rdata;
              osr_count <= 4'd8;
              pc        <= pc + 1;
            end
          end else begin // PUSH
            if (flag_6 && !isr_full) begin
              pc <= pc + 1;
            end else if (rx_full) begin
              if (!flag_5) pc <= pc + 1;
            end else begin
              isr       <= 8'h00;
              isr_count <= 4'd0;
              pc        <= pc + 1;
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
            3'b011: begin //NULL(discard)
            end
            3'b100: begin //exec
            end
            3'b101: begin //PC (computed jump)
              pc <= mov_result[4:0];
            end
            3'b110: begin //ISR
              isr <= mov_result;
            end
            3'b111: begin //osr
              osr <= mov_result;
            end
            default ;
          endcase
          if (dest != 3'b101) pc <= pc + 1;
        end

        3'b110: begin // IRQ: not implemented, executes as a no-op
          pc <= pc + 1;
        end

        3'b111: begin  // SET
          // The immediate is zero-extended: SET PINS also clears uo_out[7:5]
          // (RP2040 would leave pins outside the SET range alone).
          case (dest)
            3'b000: pins_out <= {3'b000, set_data};
            3'b001: x        <= {3'b000, set_data};
            3'b010: y        <= {3'b000, set_data};
            3'b100: pins_oe  <= {3'b000, set_data};
            default: ;
          endcase
          pc <= pc + 1;
        end

        default: pc <= pc + 1;
      endcase

      // Side-set drives pin 1 even if the instruction stalls, and wins over
      // the instruction's own write to that pin
      if (side_en)
        pins_out[1] <= side_val;
      if (!stall)
        delay_cnt <= delay;
    end
  end

  // List all unused inputs to prevent warnings
  // wait_src is a reserved instruction field (WAIT always uses GPIO)
  wire _unused = &{ena, uio_in[6:4], uio_in[2], index[4:3],
                   wait_src, 1'b0};

`ifdef FORMAL
  `include "pio_props.vh"
`endif

endmodule


module fifo #( 
  parameter DATA_WIDTH = 8,
  parameter ADDR_WIDTH = 2
) (
  input wire                  clk,
  input wire                  rst_n,
  input wire                  clr,    // synchronous flush
  input wire                  wr_en,
  input wire                  rd_en,
  input wire [DATA_WIDTH-1:0] data_in,
  output wire [DATA_WIDTH-1:0] data_out,
  output wire                 full,
  output wire                 empty
);

  localparam DEPTH = 1 << ADDR_WIDTH;

  reg [ADDR_WIDTH:0] wr_ptr;
  reg [ADDR_WIDTH:0] rd_ptr;

  reg [DATA_WIDTH-1:0] mem [0:DEPTH-1];

  assign full = (wr_ptr[ADDR_WIDTH] != rd_ptr[ADDR_WIDTH] 
                && wr_ptr[ADDR_WIDTH-1:0] == rd_ptr[ADDR_WIDTH-1:0]);
  assign empty = (wr_ptr == rd_ptr);

  assign data_out = mem[rd_ptr[ADDR_WIDTH-1:0]];

  always @ (posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      wr_ptr <= 0;
      rd_ptr <= 0;
    end else if (clr) begin
      wr_ptr <= 0;
      rd_ptr <= 0;
    end else begin
      if (!full && wr_en) begin
        mem[wr_ptr[ADDR_WIDTH-1:0]] <= data_in;
        wr_ptr <= wr_ptr + 1;
      end
      if (!empty && rd_en) begin
        rd_ptr <= rd_ptr + 1;
      end
    end
  end

endmodule


// SPI host interface: mode 0 (CPOL=0, CPHA=0), MSB first, single device.
// SCK must be <= clk/8.
//
// Each cs_n-low transaction starts with a command byte {op[3:0], arg[3:0]};
// MISO returns the status byte while the command shifts in.
//   0x00  STATUS      clear sticky tx_ovf / rx_udf (after reporting them)
//   0x1a  WRITE_IMEM  {hi, lo} pairs, written at a, a+1, ... (wraps at 32)
//   0x5a  WRITE_IMEM  same, starting at 16 + a
//   0x20  WRITE_TX    data bytes into TX FIFO (dropped + tx_ovf when full)
//   0x30  READ_RX     data bytes out of RX FIFO (0x00 + rx_udf when empty)
//   0x4c  CTRL        c[0] running <= c[0], c[1] step, c[2] SM reset, c[3] FIFO flush
// Status: {running, tx_full, tx_empty, rx_full, rx_empty, tx_ovf, rx_udf, 1}
module spi_host_if (
  input  wire        clk,
  input  wire        rst_n,
  input  wire        sck,
  input  wire        cs_n,
  input  wire        mosi,
  output wire        miso,
  input  wire        tx_full,
  input  wire        tx_empty,
  input  wire        rx_full,
  input  wire        rx_empty,
  input  wire  [7:0] rx_rdata,
  output reg         imem_we,
  output reg   [4:0] imem_addr,
  output reg  [15:0] imem_wdata,
  output reg         tx_wr_en,
  output reg   [7:0] tx_wdata,
  output reg         rx_rd_en,
  output reg         running,
  output reg         sm_step,
  output reg         sm_rst,
  output reg         fifo_clr
);

  localparam CMD_STATUS     = 4'h0;
  localparam CMD_WRITE_IMEM = 4'h1;
  localparam CMD_WRITE_TX   = 4'h2;
  localparam CMD_READ_RX    = 4'h3;
  localparam CMD_CTRL       = 4'h4;
  localparam CMD_WRITE_IMEM_HI = 4'h5;  // WRITE_IMEM starting at 16 + a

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

  wire [7:0] rx_byte   = {rx_shift[6:0], mosi_q[1]};
  wire       byte_done = cs_active && sck_rise && (bit_cnt == 3'd7);
  wire [7:0] status    = {running, tx_full, tx_empty, rx_full, rx_empty,
                          tx_ovf, rx_udf, 1'b1};

  assign miso = cs_active & tx_shift[7];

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
      imem_we       <= 0;
      imem_addr     <= 0;
      imem_wdata    <= 0;
      tx_wr_en      <= 0;
      tx_wdata      <= 0;
      rx_rd_en      <= 0;
      running       <= 0;
      sm_step       <= 0;
      sm_rst        <= 0;
      fifo_clr      <= 0;
    end else begin
      sck_q  <= {sck_q[1:0], sck};
      cs_q   <= {cs_q[1:0], cs_n};
      mosi_q <= {mosi_q[0], mosi};

      // Strobes are one-shot
      imem_we  <= 1'b0;
      tx_wr_en <= 1'b0;
      rx_rd_en <= 1'b0;
      sm_step  <= 1'b0;
      sm_rst   <= 1'b0;
      fifo_clr <= 1'b0;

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
            addr     <= {rx_byte[7:4] == CMD_WRITE_IMEM_HI, rx_byte[3:0]};
            case (rx_byte[7:4])
              CMD_STATUS: begin
                tx_ovf <= 1'b0;
                rx_udf <= 1'b0;
              end
              CMD_CTRL: begin
                running  <= rx_byte[0];
                sm_step  <= rx_byte[1];
                sm_rst   <= rx_byte[2];
                fifo_clr <= rx_byte[3];
              end
              default: ;
            endcase
          end else begin
            case (cmd_op)
              CMD_WRITE_IMEM, CMD_WRITE_IMEM_HI: begin
                if (!hi_valid) begin
                  hi_byte  <= rx_byte;
                  hi_valid <= 1'b1;
                end else begin
                  imem_we    <= 1'b1;
                  imem_addr  <= addr;
                  imem_wdata <= {hi_byte, rx_byte};
                  addr       <= addr + 1;
                  hi_valid   <= 1'b0;
                end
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
