// Rev. A (taped-out RTL, commit 87b075d) driven over Wishbone exactly as firmware/reva/ does it.
// Per decision: poll IRQ_FLAGS until bit 0, clear it, point FFT_DATA at bin 0 and read 32 bins,
// point FEATURE_DATA at 0 and read 8 features, read CLASS_RESULT, then read STATUS and IRQ_FLAGS
// again (the firmware's overrun check). The pipeline is never paused.
// The ADC is the MCP3201 model of verilog/dv/audit/tb_chain.v. Stimulus codes.hex, output reva_out.txt:
//   S <w> <64 samples as stored in sample_buf>   at every full buffer with enable set
//   B <32 bins>  F <8 features>  C <class_result> P <status after> <irq after>
`timescale 1ns/1ps
module tb_reva_bus;
  reg clk = 0, rst = 1; always #25 clk = ~clk;                 // 20 MHz
  reg cyc = 0, stb = 0, we = 0; reg [3:0] sel = 0; reg [31:0] dat = 0, adr = 0;
  wire ack; wire [31:0] dato; wire [127:0] la_out; wire [15:0] io_out, io_oeb; wire [2:0] irq;
  reg miso = 1'b0; wire [15:0] io_in = {15'd0, miso};
  senseedge_top dut (.wb_clk_i(clk), .wb_rst_i(rst), .wbs_stb_i(stb), .wbs_cyc_i(cyc), .wbs_we_i(we),
    .wbs_sel_i(sel), .wbs_dat_i(dat), .wbs_adr_i(adr), .wbs_ack_o(ack), .wbs_dat_o(dato),
    .la_data_in(128'd0), .la_data_out(la_out), .la_oenb({128{1'b1}}), .io_in(io_in), .io_out(io_out),
    .io_oeb(io_oeb), .irq(irq));
  wire sclk = io_out[1], csn = io_out[2];

  reg [11:0] code [0:1024*1024-1];
  integer sidx = 0, fall = 0, ncodes; reg [11:0] cur;
  always @(negedge csn) if (!rst) begin cur = code[sidx]; sidx = sidx + 1; fall = 0; miso <= 1'b1; end
  always @(negedge sclk) if (!csn) begin
    fall = fall + 1;
    if (fall == 2)                    miso <= #5 1'b0;
    else if (fall >= 3 && fall <= 14) miso <= #5 cur[14 - fall];
    else if (fall >= 15)              miso <= #5 cur[fall - 14];
  end

  // The management core runs from SPI flash: model each bus access as GAP idle clocks apart.
  integer gap;
  task wb_write(input [31:0] a, input [31:0] d);
    begin @(posedge clk); cyc <= 1; stb <= 1; we <= 1; sel <= 4'hF; adr <= a; dat <= d;
      @(posedge clk); wait (ack === 1'b1); @(posedge clk); cyc <= 0; stb <= 0; we <= 0; repeat (gap) @(posedge clk); end
  endtask
  task wb_read(input [31:0] a, output [31:0] d);
    begin @(posedge clk); cyc <= 1; stb <= 1; we <= 0; sel <= 4'hF; adr <= a;
      @(posedge clk); wait (ack === 1'b1); d = dato; @(posedge clk); cyc <= 0; stb <= 0; repeat (gap) @(posedge clk); end
  endtask

  integer fd, nwin, w, i, div, ndec; reg [31:0] r;
  always @(posedge clk) if (dut.samples_valid && dut.enable) begin
    #1 $fwrite(fd, "S %0d", sidx);
    for (i = 0; i < 64; i = i + 1) $fwrite(fd, " %0d", $signed(dut.u_spi_adc.sample_buf[i]));
    $fwrite(fd, "\n");
  end

  initial begin
    $readmemh("codes.hex", code);
    if (!$value$plusargs("nwin=%d", nwin)) nwin = 1;
    if (!$value$plusargs("div=%d", div)) div = 4;
    if (!$value$plusargs("gap=%d", gap)) gap = 40;
    fd = $fopen("reva_out.txt", "w");
    repeat (10) @(posedge clk); rst = 0; repeat (5) @(posedge clk);
    wb_write(32'h3000_001C, div);
    wb_write(32'h3000_0018, 32'h7);
    wb_write(32'h3000_0000, 32'd1);
    ndec = 0;
    while (ndec < nwin) begin
      wb_read(32'h3000_0018, r);
      if (r[0]) begin
        wb_write(32'h3000_0018, 32'h1);
        wb_write(32'h3000_0010, 32'd0);
        $fwrite(fd, "B");
        for (i = 0; i < 32; i = i + 1) begin wb_read(32'h3000_0010, r); $fwrite(fd, " %0d", r[15:0]); end
        wb_write(32'h3000_0014, 32'd0);
        $fwrite(fd, "\nF");
        for (i = 0; i < 8; i = i + 1) begin wb_read(32'h3000_0014, r); $fwrite(fd, " %0d", r[7:0]); end
        wb_read(32'h3000_0008, r); $fwrite(fd, "\nC %0d\n", r);
        wb_read(32'h3000_0004, r); $fwrite(fd, "P %0d", r);
        wb_read(32'h3000_0018, r); $fwrite(fd, " %0d\n", r);
        ndec = ndec + 1;
      end
    end
    $fclose(fd); $finish;
  end
endmodule
