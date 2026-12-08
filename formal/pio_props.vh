// Formal properties of one state machine (module pio_sm).
// Included inside pio_sm by src/project.v under `ifdef FORMAL; run_formal.sh
// proves them on sm0 while sm1 runs alongside, anything it likes.
// Under FORMAL the IMEM write port is driven by the solver (see project.v), so
// any word can be written to any address on any cycle. Every property must
// therefore hold for ANY program, even one rewritten while running.
// Each property is labelled; formal/run_formal.sh proves them one at a time.

  localparam [2:0] F_JMP = 3'd0, F_WAIT = 3'd1, F_IN = 3'd2, F_OUT = 3'd3,
                   F_PUSHPULL = 3'd4, F_MOV = 3'd5, F_SET = 3'd7;
  localparam [2:0] F_DEST_PINS = 3'd0, F_DEST_X = 3'd1, F_DEST_Y = 3'd2,
                   F_DEST_PINDIRS = 3'd4, F_DEST_PC = 3'd5, F_DEST_ISR = 3'd6,
                   F_DEST_OSR = 3'd7;

  reg        f_past_valid = 1'b0;
  reg        f_rst_n_q;
  reg        f_exec;     // the last edge issued an instruction
  reg        f_sm_rst;   // the last edge applied a CTRL soft reset
  reg        f_counting; // the last edge counted down a delay
  reg        f_stall;    // the instruction issued at the last edge stalled
  reg [3:0]  f_delay_cnt;
  reg [2:0]  f_jit;      // the jitter the last edge's instruction got
  reg        f_was_reset;  // rst_n has been low
  reg [15:0] f_tmr;
  reg        f_tmr_read; // IN TIMER or TIME16 issued at the last edge
  reg        f_sm_exec;  // the last edge was a state machine cycle
  reg [3:0]  f_mt_hits, f_mt_irq;
  reg        f_mt_frame, f_mt_halt, f_ctrl;
  reg [15:0] f_instr;
  reg [4:0]  f_pc;
  reg [7:0]  f_x, f_y, f_isr, f_osr, f_pins_out, f_pins_oe;
  reg        f_wait_cond;
  reg        f_bc_pending;
  reg [31:0] f_crc, f_crc_init;
  reg [15:0] f_crc_init_b;
  reg        f_crc_touch;  // SET CRC or a fed IN/OUT PINS at the last edge
  reg        f_lc_tx;
  reg [7:0]  f_lc_keep;    // pins an encoded OUT PINS must not touch
  reg        f_lc_idle;
  reg [3:0]  f_irq;
  reg        f_lc_stuffw;  // a stuffed TX bit went onto the coded pins at the last edge
  reg [7:0]  f_lc_stuff_pins; // the coded pins' values it wrote (lc_pins_out)
  reg [15:0] f_bitdiv;
  reg [7:0]  f_sm_in;
  reg        f_execd;    // the instruction at the last edge came from EXEC
  reg [2:0]  f_bank;
  reg        f_host_bank;  // SMCFG set the bank at the last edge
  reg [7:0]  f_link;
  reg [2:0]  f_side_pin;
  reg [7:0]  f_ev;
  reg        f_skip;     // SKIP's condition held at the last edge
  reg [3:0]  f_count;
  reg        f_live_q;   // f_live held at the last edge too
  reg        f_t;        // the timeout had run out (T) at the last edge
  reg        f_wrap_en;
  reg [4:0]  f_wrap_top, f_wrap_bot;

  always @(posedge clk) begin
    f_past_valid <= 1'b1;
    f_rst_n_q    <= rst_n;
    f_exec       <= issue;
    f_sm_rst     <= sm_rst;
    f_counting   <= sm_exec && !sm_rst && delay_cnt != 4'd0;
    f_jit        <= jit;
    f_was_reset  <= f_was_reset || !rst_n;
    f_tmr        <= tmr;
    f_tmr_read   <= tmr_read;
    f_sm_exec    <= sm_exec;
    f_mt_hits    <= mt_hits;
    f_mt_irq     <= mt_irq;
    f_mt_frame   <= mt_frame;
    f_mt_halt    <= mt_halt;
    f_ctrl       <= hcmd && (host_op == CMD_CTRL);
    f_stall      <= stall;
    f_delay_cnt  <= delay_cnt;
    f_instr      <= instr_reg;
    f_pc         <= pc;
    f_x          <= x;
    f_y          <= y;
    f_isr        <= isr;
    f_osr        <= osr;
    f_pins_out   <= pins_out;
    f_pins_oe    <= pins_oe;
    f_wait_cond  <= wait_cond;
    f_bc_pending <= bc_pending;
    f_crc        <= crc;
    f_crc_init   <= crc_init;
    f_crc_init_b <= crc_init_b;
    f_crc_touch  <= set_crc || crc_out || crc_in || crc_drain;
    f_lc_tx      <= lc_tx;
    f_lc_keep    <= ~lc_pin_mask & ~lc_diff_mask;
    f_lc_idle    <= lc_idle;
    f_irq        <= irq;
    f_lc_stuffw  <= lc_strobe && lc_tx_stuff;
    f_lc_stuff_pins <= lc_pins_out;
    f_bitdiv     <= bitdiv;
    f_sm_in      <= in_pins;   // what JMP PIN sees (the decoded view while receiving)
    f_execd      <= exec_pending;
    f_bank       <= bank;
    f_host_bank  <= host_bank;
    f_link       <= link;
    f_side_pin   <= side_pin;
    f_ev         <= ev;
    f_skip       <= skip_cond;
    f_count      <= in_count;
    f_live_q     <= f_live;
    f_t          <= t_flag;
    f_wrap_en    <= wrap_en;
    f_wrap_top   <= wrap_top;
    f_wrap_bot   <= wrap_bot;
  end

  wire [2:0] f_op   = f_instr[15:13];
  wire [2:0] f_sel  = f_instr[7:5];
  wire       f_pull = (f_op == F_PUSHPULL) &&  f_instr[7];
  wire       f_push = (f_op == F_PUSHPULL) && !f_instr[7];
  wire       f_side_en  = f_instr[12];
  wire       f_side_val = f_instr[11];
  wire [2:0] f_delay    = f_instr[10:8];
  // pins_out with the side-set pin masked off when the last instruction side-set it
  wire [7:0] f_side_mask = f_side_en ? ~(8'd1 << f_side_pin) : 8'hFF;
  wire       f_alu  = (f_op == F_MOV) && (f_sel == 3'd4);  // ALU (MOV destination 4)
  wire       f_alu_unary = f_instr[4] && f_instr[3];        // INC / DEC
  // CMP's operands as the last edge saw them
  wire [7:0] f_alu_cmp_d = (f_instr[1:0] == 2'd1) ? f_y : f_x;
  wire [7:0] f_alu_cmp_s = (f_instr[1:0] == 2'd0) ? f_y : (f_instr[1:0] == 2'd1) ? f_x :
                           (f_instr[1:0] == 2'd2) ? f_isr : f_osr;
  // pins_out with the coded pins masked off when a stuffed bit went out
  wire [7:0] f_stuff_mask = f_lc_stuffw ? f_lc_keep : 8'hFF;
  // No async reset at or since the last clock edge
  wire       f_live = f_past_valid && f_rst_n_q && rst_n;
  // The last clock edge executed f_instr
  wire       f_step = f_live && f_exec;
  // The PC after f_instr if it didn't jump (an EXEC leaves it alone)
  // (WRAP: the word after wrap_top is wrap_bot)
  function [4:0] f_after(input [4:0] p);
    f_after = (f_wrap_en && p == f_wrap_top) ? f_wrap_bot : p + 5'd1;
  endfunction
  wire [4:0] f_next = f_execd ? f_pc : f_after(f_pc);
  // Extension instructions (PUSH / PULL encoding with bit 4 set): [7:5] the operation
  wire       f_ext  = (f_op == F_PUSHPULL) && f_instr[4];
  wire [2:0] f_xop  = f_instr[7:5];
  wire       f_xinc = f_ext && (f_xop == 3'd5 || f_xop == 3'd6) && f_instr[0];  // LOAD / STORE, inc

  always @(*) begin
    // ---- Clock divider: outside a CTRL step, instructions issue only on a tick
    if (issue && !sm_step && !exec_pending)
      p_clkdiv_gates_issue: assert (running && div_cnt >= clkdiv);
    if (!rst_n)
      p_reset_clkdiv: assert (div_cnt == 16'd0 && clkdiv == 16'd0);

    // ---- Reset -----------------------------------------------------------
    // ---- CRC: changes only on SET CRC, a fed IN/OUT PINS, or a queued bit ---
    if (f_live && !f_sm_rst && !f_crc_touch)
      p_crc_holds: assert (crc == f_crc);
    if (!rst_n)
      p_reset_line: assert (!lc_rx && !lc_tx && !lc_err && linecfg == 12'd0);
    if (!rst_n)
      // (the CRC setup has no reset: the host writes it before use)
      p_reset_crc: assert (crc == 32'd0 && crc_feed == 2'b00 && !crc_sel);
    if (!rst_n)
      p_reset_bitclk: assert (bc_phase == 16'd0 && !bc_pending && bitdiv == 16'd40 &&
                              bitcfg == 4'd0);
    if (!rst_n)
      p_reset_clears_state: assert (pc == 0 && x == 0 && y == 0 && isr == 0 && osr == 0 &&
                                    pins_out == PINS_RESET && pins_oe == 0);

    // ---- CTRL soft reset clears the SM like rst_n ----------------------------
    if (f_live && f_sm_rst)
      p_sm_rst_clears_state: assert (pc == 0 && x == 0 && y == 0 && isr == 0 && osr == 0 &&
                                     pins_out == PINS_RESET && pins_oe == 0);

    // ---- A stuffed TX bit always reaches the coded pins (it wins over the
    //      program's own writes in that cycle) and touches nothing else on its own
    if (f_live && !f_sm_rst && f_lc_stuffw)
      p_line_stuff_drives: assert ((pins_out & ~f_lc_keep) == (f_lc_stuff_pins & ~f_lc_keep));

    // ---- A halted or delaying SM holds all of its state (but a stuffed bit) --
    if (f_live && !f_exec && !f_sm_rst)
      p_halted_holds: assert (pc == f_pc && x == f_x && y == f_y && isr == f_isr &&
                              osr == f_osr && pins_oe == f_pins_oe &&
                              (pins_out & f_stuff_mask) == (f_pins_out & f_stuff_mask));

    // ---- Delay: counts down one per running cycle, loaded when an
    //      instruction completes, untouched by a stalled one ------------------
    if (f_live && f_counting)
      p_delay_counts_down: assert (delay_cnt == f_delay_cnt - 4'd1);
    if (f_live && !f_sm_rst && !f_exec && !f_counting)
      p_delay_holds_halted: assert (delay_cnt == f_delay_cnt);
    if (f_live && f_sm_rst)
      p_sm_rst_clears_delay: assert (delay_cnt == 4'd0);
    if (!rst_n)
      p_reset_clears_delay: assert (delay_cnt == 4'd0);

    // ---- Random source, timer, matcher -----------------------------------------
    if (!rst_n)
      p_reset_aux: assert (lfsr == 16'hACE1 && tmr == 8'd0 && tmr_cnt == 7'd0 &&
                           mt_idx == 4'd0 && mt_hits == 4'd0 && mt_seen == 4'd0 &&
                           rand_mask == 8'hFF && jit_mask == 3'd0 && tmr_pre == 3'd0 &&
                           mt_cfg == 6'd0 && mt_rcfg == 28'd0);
    // the LFSR never locks up at 0 (a seed of 0 loads 1)
    if (f_was_reset && rst_n)
      p_lfsr_nonzero: assert (lfsr != 16'd0);
    // the timer only counts up, by at most one, and sticks at 255, unless read
    if (f_live && !f_sm_rst && !f_tmr_read)
      p_timer_counts_up: assert (tmr == f_tmr || (f_sm_exec && f_tmr != 16'hFFFF && tmr == f_tmr + 16'd1));
    // hit flags only gather within a frame
    if (f_live && !f_sm_rst && !f_mt_frame)
      p_match_hits_gather: assert ((mt_hits & f_mt_hits) == f_mt_hits);
    // a trip with IRQ on leaves the flag set; with halt on it stops the state
    // machine (unless a CTRL came in the same cycle)
    if (f_live)
      p_match_sets_irq: assert ((irq & f_mt_irq) == f_mt_irq);
    if (f_live && f_mt_halt && !f_ctrl)
      p_match_halts: assert (!running);

    if (f_step) begin
      // ---- Delay/side-set ------------------------------------------------------
      // (SET OSR's delay field is its immediate: no delay)
      // (plus jitter, when the instruction completes)
      p_delay_loaded: assert (delay_cnt == (f_stall ? 4'd0 :
                              ((f_op == F_SET && f_sel == 3'd7) ? 4'd0 : {1'b0, f_delay}) + {1'b0, f_jit}));
      if (f_side_en && f_stuff_mask[f_side_pin])
        p_side_set_drives_pin1: assert (pins_out[f_side_pin] == f_side_val);
      // ---- Progress: everything except JMP/WAIT/PUSH/PULL and writes to PC
      //      advances by one (IRQ included: it is a no-op) --------------------
      if (f_op != F_JMP && f_op != F_WAIT && f_op != F_PUSHPULL && !(f_op == 3'd6 && f_instr[7]) &&
          !((f_op == F_OUT || f_op == F_MOV) && f_sel == F_DEST_PC))
        p_pc_advances: assert (pc == f_next);

      // ---- WAIT stalls without side effects, until the timeout runs out ------
      if (f_op == F_WAIT && !f_wait_cond && !f_t)
        p_wait_stalls: assert (pc == f_pc && x == f_x && y == f_y && isr == f_isr &&
                               osr == f_osr && pins_oe == f_pins_oe &&
                               (pins_out & f_side_mask & f_stuff_mask) ==
                               (f_pins_out & f_side_mask & f_stuff_mask));

      // ---- WAIT BIT: WAIT 1 BIT completes exactly when a strobe was held;
      //      WAIT 0 BIT never stalls, drops the held strobe and restarts the
      //      bit clock half a period from the next strobe ------------------------
      if (f_op == F_WAIT && f_sel[1:0] == 2'b01)
        p_wait_bit: assert (pc == ((!f_sel[2] || f_bc_pending || f_t) ? f_next : f_pc));
      if (f_op == F_WAIT && f_sel[1:0] == 2'b01 && !f_sel[2])
        p_wait_bit_realign: assert (!bc_pending && bc_phase == {1'b0, f_bitdiv[15:1]});

      // ---- IRQ: IRQ SET n leaves flag n set (a set wins over any clear);
      //      WAIT pol IRQ n completes exactly when flag n was pol --------------
      if (f_op == 3'd6 && !f_instr[7] && !f_instr[6] && !f_instr[4])
        p_irq_set: assert (irq[f_instr[1:0]]);
      // ... or global event flag index[2:0] with index[4] (seen by every state machine)
      if (f_op == 3'd6 && !f_instr[7] && !f_instr[6] && f_instr[4])
        p_ev_set: assert (ev[f_instr[2:0]]);
      // ---- CALL / RET (IRQ encodings with bit 7 set) -------------------------
      if (f_op == 3'd6 && f_instr[7] && !f_instr[6] && !f_host_bank)
        p_call: assert (pc == f_instr[4:0] && bank == f_bank && link == {f_bank, f_next});
      if (f_op == 3'd6 && f_instr[7] && f_instr[6] && !f_instr[5] && !f_host_bank)
        p_ret: assert ({bank, pc} == f_link);
      // ---- SKIP (bits 7:5 = 111): over the next word exactly when the flags say
      if (f_op == 3'd6 && f_instr[7] && f_instr[6] && f_instr[5] && !f_host_bank)
        p_skip: assert (bank == f_bank && pc == (f_skip ? f_after(f_next) : f_next));
      if (f_op == F_WAIT && f_sel[1:0] == 2'b10)
        p_wait_irq: assert (pc == (((f_instr[4] ? f_ev[f_instr[2:0]] : f_irq[f_instr[1:0]]) == f_sel[2] || f_t)
                                   ? f_next : f_pc));
      // ---- Timeout: once T is set, every WAIT goes on
      if (f_op == F_WAIT && f_t)
        p_wait_timeout: assert (pc == f_next);
      // ---- TMO clears T
      if (f_ext && f_xop == 3'd2)
        p_tmo_clears_t: assert (!t_flag);

      // ---- CRC: SET CRC with bit 0 restarts it from the start value ---------
      if (f_op == F_SET && f_sel == 3'd3 && f_instr[0])
        p_crc_restart: assert (crc == (f_instr[4] ? {f_crc_init_b, 16'd0} : f_crc_init));

      // ---- Line coder: SET LINE with bit 2 restarts it at the idle level;
      //      an encoded OUT PINS changes only the coded pin and its complement
      //      (and the side-set pin, if the instruction side-sets) -------------
      if (f_op == F_SET && f_sel == 3'd5 && f_instr[2])
        p_line_restart: assert (lc_tx_lvl == f_lc_idle && lc_rx_prev == f_lc_idle &&
                                lc_tx_run == 3'd0 && lc_rx_run == 3'd0 && !lc_err);
      if (f_op == F_OUT && f_sel == F_DEST_PINS && f_lc_tx)
        p_line_out_coded_pins_only: assert (((pins_out ^ f_pins_out) & f_lc_keep & f_side_mask) == 8'd0);

      // ---- Shift registers --------------------------------------------------
      if (f_op == F_OUT)
        p_out_shifts_osr: assert (osr == (f_osr >> f_count));
      if (f_op == F_IN)
        p_in_shifts_isr: assert ((isr >> f_count) == (f_isr & (8'hFF >> f_count)));

      // ---- JMP PIN0 / PIN1 jump exactly when that (synchronized) pin is high
      // ---- IN TIMER restarts the timer; MOV FRAME starts a new frame -------
      if ((f_op == F_IN && f_sel == 3'd4) || (f_ext && f_xop == 3'd3))
        p_timer_restarts: assert (tmr == 8'd0 && tmr_cnt == 7'd0);
      if (f_op == F_MOV && f_sel == 3'd3)
        p_frame_restarts: assert (mt_idx == 4'd0 && mt_hits == 4'd0);

      if (f_op == F_JMP && f_sel[2:1] == 2'b11)
        p_jmp_pin: assert (pc == (f_sm_in[f_sel[0]] ? f_instr[4:0] : f_next));

      // ---- ALU: ADD X, Y gives X + Y with the carry, CMP changes no register
      if (f_alu && f_instr[4:0] == 5'd0)
        p_alu_add: assert ({flag_c, x} == {1'b0, f_x} + {1'b0, f_y} && flag_z == (x == 8'd0));
      if (f_alu && f_instr[4:2] == 3'd5)
        p_alu_cmp: assert (x == f_x && y == f_y && isr == f_isr && osr == f_osr &&
                           flag_c == (f_alu_cmp_d >= f_alu_cmp_s) && flag_z == (f_alu_cmp_d == f_alu_cmp_s));

      // ---- JMP X--/Y-- never underflow (documents a deviation from RP2040) --
      if (f_op == F_JMP && f_sel == 3'd2)
        p_x_dec_saturates: assert (x == ((f_x == 0) ? 8'd0 : f_x - 8'd1));
      if (f_op == F_JMP && f_sel == 3'd4)
        p_y_dec_saturates: assert (y == ((f_y == 0) ? 8'd0 : f_y - 8'd1));

      // ---- SET PINS zero-extends, so uo_out[7:5] are cleared ----------------
      if (f_op == F_SET && f_sel == F_DEST_PINS)
        p_set_pins_5bit: assert ((pins_out[7:5] & f_stuff_mask[7:5]) == 3'b000);

      // ---- Frame conditions: who may write each register --------------------
      if (x != f_x)
        p_x_writers: assert (((f_op == F_SET || f_op == F_OUT || f_op == F_MOV) && f_sel == F_DEST_X) ||
                             (f_op == F_JMP && f_sel == 3'd2) || f_alu || f_xinc ||
                             (f_ext && (f_xop == 3'd1 || f_xop == 3'd3 || (f_xop == 3'd7 && f_instr[1:0] == 2'd0))));
      if (y != f_y)
        p_y_writers: assert (((f_op == F_SET || f_op == F_OUT || f_op == F_MOV) && f_sel == F_DEST_Y) ||
                             (f_op == F_JMP && f_sel == 3'd4) || f_alu || f_xinc ||
                             (f_ext && (f_xop == 3'd3 || (f_xop == 3'd7 && f_instr[1:0] == 2'd1))));
      if ((pins_out & f_side_mask & f_stuff_mask) != (f_pins_out & f_side_mask & f_stuff_mask))
        p_pins_out_writers: assert ((f_op == F_SET || f_op == F_OUT || f_op == F_MOV) &&
                                    f_sel == F_DEST_PINS);
      if (pins_oe != f_pins_oe)
        p_pins_oe_writers: assert ((f_op == F_SET || f_op == F_OUT) && f_sel == F_DEST_PINDIRS);
      if (isr != f_isr)
        p_isr_writers: assert (f_op == F_IN || (f_push && !f_ext) ||
                               (f_ext && ((f_xop == 3'd4 && f_instr[0]) || (f_xop == 3'd5 && f_instr[1]) ||
                                          (f_xop == 3'd7 && f_instr[1:0] == 2'd2))) ||
                               ((f_op == F_OUT || f_op == F_MOV) && f_sel == F_DEST_ISR) ||
                               (f_alu && f_alu_unary && f_instr[1:0] == 2'd2));
      if (osr != f_osr)
        p_osr_writers: assert (f_op == F_OUT || (f_pull && !f_ext) ||
                               (f_ext && ((f_xop == 3'd5 && !f_instr[1]) || (f_xop == 3'd7 && f_instr[1:0] == 2'd3))) || (f_op == F_MOV && f_sel == F_DEST_OSR) ||
                               (f_op == F_SET && f_sel == 3'd7) ||
                               (f_alu && f_alu_unary && f_instr[1:0] == 2'd3));
    end
  end
