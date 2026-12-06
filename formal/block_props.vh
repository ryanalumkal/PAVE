// Formal properties of one PIO block (IRQ flags, pin rotation, reset).
// Included inside pio_block by src/project.v under `ifdef FORMAL.

  reg        fb_past_valid = 1'b0;
  reg        fb_rst_n_q;
  reg        fb_live_q;
  reg [3:0]  fb_irq, fb_irq_set, fb_irq_clr;
  wire       fb_live = fb_past_valid && fb_rst_n_q && rst_n;

  always @(posedge clk) begin
    fb_past_valid <= 1'b1;
    fb_rst_n_q    <= rst_n;
    fb_live_q     <= fb_live;
    fb_irq        <= irq;
    fb_irq_set    <= irq_set0 | irq_set1;
    fb_irq_clr    <= irq_clr0 | irq_clr1;
  end

  always @(*) begin
    // each physical pin carries the state machine pin rotated by its pin base
    p_pin_rotate: assert (
      out0[0] == smo0[3'd0 - base0] && out0[5] == smo0[3'd5 - base0] &&
      out1[2] == smo1[3'd2 - base1] && out1[7] == smo1[3'd7 - base1] &&
      oe0[3]  == smoe0[3'd3 - base0] && oe1[6] == smoe1[3'd6 - base1]);
    // IRQ flags: a set wins over a clear; nothing else changes them
    if (fb_live && fb_live_q)
      p_irq_flags: assert (irq == ((fb_irq & ~fb_irq_clr) | fb_irq_set));
    if (!rst_n)
      p_reset_block: assert (base0 == 3'd0 && base1 == 3'd0 && bank0 == 2'd0 && bank1 == 2'd1 &&
                             irq == 4'd0);
  end
