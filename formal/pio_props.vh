// Formal properties for tt_um_ryanalumkal.
// Included inside the module body by src/project.v under `ifdef FORMAL.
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
  reg [2:0]  f_delay_cnt;
  reg [15:0] f_instr;
  reg [4:0]  f_pc;
  reg [7:0]  f_x, f_y, f_isr, f_osr, f_pins_out, f_pins_oe;
  reg        f_wait_cond;
  reg [7:0]  f_sm_in;
  reg [3:0]  f_count;
  reg        f_live_q;   // f_live held at the last edge too
  reg [7:0]  f_ui_q1, f_ui_q2;   // ui_in one and two edges ago
  reg        f_sda_q1, f_sda_q2; // uio_in[7] one and two edges ago

  always @(posedge clk) begin
    f_past_valid <= 1'b1;
    f_rst_n_q    <= rst_n;
    f_exec       <= issue;
    f_sm_rst     <= sm_rst;
    f_counting   <= sm_exec && !sm_rst && delay_cnt != 3'd0;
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
    f_sm_in      <= sm_in;
    f_count      <= in_count;
    f_live_q     <= f_live;
    f_ui_q1      <= ui_in;
    f_ui_q2      <= f_ui_q1;
    f_sda_q1     <= uio_in[7];
    f_sda_q2     <= f_sda_q1;
  end

  wire [2:0] f_op   = f_instr[15:13];
  wire [2:0] f_sel  = f_instr[7:5];
  wire       f_pull = (f_op == F_PUSHPULL) &&  f_instr[7];
  wire       f_push = (f_op == F_PUSHPULL) && !f_instr[7];
  wire       f_side_en  = f_instr[12];
  wire       f_side_val = f_instr[11];
  wire [2:0] f_delay    = f_instr[10:8];
  // pins_out with the side-set pin masked off when the last instruction side-set it
  wire [7:0] f_side_mask = f_side_en ? 8'hFD : 8'hFF;
  // No async reset at or since the last clock edge
  wire       f_live = f_past_valid && f_rst_n_q && rst_n;
  // The last clock edge executed f_instr
  wire       f_step = f_live && f_exec;

  always @(*) begin
    // ---- Pins / host interface -------------------------------------------
    p_uio_oe_host_fixed: assert (uio_oe[6:0] == 7'b111_0100);
    p_uio_out_only_on_outputs: assert ((uio_out & ~uio_oe) == 8'h00);
    // uio[7] is open drain: it only ever drives 0, and only when PINDIRS[0]
    // is set and pin 0 is written low
    p_od_drives_low_only: assert (uio_out[7] == 1'b0);
    p_od_enable: assert (uio_oe[7] == (pins_oe[0] && !pins_out[0]));
    // pin 0 reads the line it drives while open drain, ui_in[0] otherwise
    // (both through the input synchronizer)
    p_od_readback: assert (sm_in[0] == (pins_oe[0] ? sda_sync : ui_sync[0]) &&
                           sm_in[7:1] == ui_sync[7:1]);
    // the synchronizer delays every input by exactly 2 clock edges
    if (f_live && f_live_q)
      p_sync_two_cycles: assert (ui_sync == f_ui_q2 && sda_sync == f_sda_q2);

    // ---- Reset -----------------------------------------------------------
    if (!rst_n)
      p_reset_syncs: assert (ui_sync == 8'h00 && sda_sync == 1'b1);
    if (!rst_n)
      p_reset_clears_state: assert (pc == 0 && x == 0 && y == 0 && isr == 0 && osr == 0 &&
                                    pins_out == PINS_RESET && pins_oe == 0);

    // ---- CTRL soft reset clears the SM like rst_n ----------------------------
    if (f_live && f_sm_rst)
      p_sm_rst_clears_state: assert (pc == 0 && x == 0 && y == 0 && isr == 0 && osr == 0 &&
                                     pins_out == PINS_RESET && pins_oe == 0);

    // ---- A halted or delaying SM holds all of its state ----------------------
    if (f_live && !f_exec && !f_sm_rst)
      p_halted_holds: assert (pc == f_pc && x == f_x && y == f_y && isr == f_isr &&
                              osr == f_osr && pins_out == f_pins_out && pins_oe == f_pins_oe);

    // ---- Delay: counts down one per running cycle, loaded when an
    //      instruction completes, untouched by a stalled one ------------------
    if (f_live && f_counting)
      p_delay_counts_down: assert (delay_cnt == f_delay_cnt - 3'd1);
    if (f_live && !f_sm_rst && !f_exec && !f_counting)
      p_delay_holds_halted: assert (delay_cnt == f_delay_cnt);
    if (f_live && f_sm_rst)
      p_sm_rst_clears_delay: assert (delay_cnt == 3'd0);
    if (!rst_n)
      p_reset_clears_delay: assert (delay_cnt == 3'd0);

    if (f_step) begin
      // ---- Delay/side-set ------------------------------------------------------
      p_delay_loaded: assert (delay_cnt == (f_stall ? 3'd0 : f_delay));
      if (f_side_en)
        p_side_set_drives_pin1: assert (pins_out[1] == f_side_val);
      // ---- Progress: everything except JMP/WAIT/PUSH/PULL and writes to PC
      //      advances by one (IRQ included: it is a no-op) --------------------
      if (f_op != F_JMP && f_op != F_WAIT && f_op != F_PUSHPULL &&
          !((f_op == F_OUT || f_op == F_MOV) && f_sel == F_DEST_PC))
        p_pc_advances: assert (pc == f_pc + 5'd1);

      // ---- WAIT stalls without side effects ---------------------------------
      if (f_op == F_WAIT && !f_wait_cond)
        p_wait_stalls: assert (pc == f_pc && x == f_x && y == f_y && isr == f_isr &&
                               osr == f_osr && pins_oe == f_pins_oe &&
                               (pins_out & f_side_mask) == (f_pins_out & f_side_mask));

      // ---- Shift registers --------------------------------------------------
      if (f_op == F_OUT)
        p_out_shifts_osr: assert (osr == (f_osr >> f_count));
      if (f_op == F_IN && f_sel != 3'd4 && f_sel != 3'd5)
        p_in_shifts_isr: assert ((isr >> f_count) == (f_isr & (8'hFF >> f_count)));

      // ---- JMP PIN0 / PIN1 jump exactly when that (synchronized) pin is high
      if (f_op == F_JMP && f_sel[2:1] == 2'b11)
        p_jmp_pin: assert (pc == (f_sm_in[f_sel[0]] ? f_instr[4:0] : f_pc + 5'd1));

      // ---- JMP X--/Y-- never underflow (documents a deviation from RP2040) --
      if (f_op == F_JMP && f_sel == 3'd2)
        p_x_dec_saturates: assert (x == ((f_x == 0) ? 8'd0 : f_x - 8'd1));
      if (f_op == F_JMP && f_sel == 3'd4)
        p_y_dec_saturates: assert (y == ((f_y == 0) ? 8'd0 : f_y - 8'd1));

      // ---- SET PINS zero-extends, so uo_out[7:5] are cleared ----------------
      if (f_op == F_SET && f_sel == F_DEST_PINS)
        p_set_pins_5bit: assert (uo_out[7:5] == 3'b000);

      // ---- Frame conditions: who may write each register --------------------
      if (x != f_x)
        p_x_writers: assert (((f_op == F_SET || f_op == F_OUT || f_op == F_MOV) && f_sel == F_DEST_X) ||
                             (f_op == F_JMP && f_sel == 3'd2));
      if (y != f_y)
        p_y_writers: assert (((f_op == F_SET || f_op == F_OUT || f_op == F_MOV) && f_sel == F_DEST_Y) ||
                             (f_op == F_JMP && f_sel == 3'd4));
      if ((pins_out & f_side_mask) != (f_pins_out & f_side_mask))
        p_pins_out_writers: assert ((f_op == F_SET || f_op == F_OUT || f_op == F_MOV) &&
                                    f_sel == F_DEST_PINS);
      if (pins_oe != f_pins_oe)
        p_pins_oe_writers: assert ((f_op == F_SET || f_op == F_OUT) && f_sel == F_DEST_PINDIRS);
      if (isr != f_isr)
        p_isr_writers: assert (f_op == F_IN || f_push ||
                               ((f_op == F_OUT || f_op == F_MOV) && f_sel == F_DEST_ISR));
      if (osr != f_osr)
        p_osr_writers: assert (f_op == F_OUT || f_pull || (f_op == F_MOV && f_sel == F_DEST_OSR));
    end
  end
