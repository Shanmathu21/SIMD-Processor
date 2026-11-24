`timescale 1ns/1ps
// ============================================================================
// tb_mm_axis_unloader - unit test of mm_axis_unloader with a BRAM model
//   send 12 rows from row 7 with random TREADY back-pressure,
//   check data order, TKEEP, TLAST only on the last beat, busy flag;
//   then a 1-row transfer from the top row.
// ============================================================================
module tb_mm_axis_unloader;
    localparam int N = 8, DW = 16, DEPTH = 512, AB = 9, RW = 128;

    logic clk = 1'b0, aresetn = 1'b0;
    always #5 clk = ~clk;

    logic          go = 0;
    logic [AB-1:0] uaddr = '0;
    logic [15:0]   urows = '0;
    wire           busy;
    wire           c_clk, c_en;
    wire [0:0]     c_we;
    wire [AB-1:0]  c_addr;
    wire [RW-1:0]  c_din, c_dout, a_unused;
    wire [RW-1:0]  tdata;
    wire [RW/8-1:0] tkeep;
    wire           tlast, tvalid, tready;

    bram_tdp_model #(.WIDTH(RW), .DEPTH(DEPTH)) bram_c (
        .clka(clk), .ena(1'b0), .wea(1'b0), .addra('0), .dina('0), .douta(a_unused),
        .clkb(c_clk), .enb(c_en), .web(c_we), .addrb(c_addr), .dinb(c_din), .doutb(c_dout));

    mm_axis_unloader #(.N(N), .DW(DW), .DEPTH(DEPTH)) dut (
        .aclk(clk), .aresetn(aresetn),
        .unload_go(go), .unload_addr(uaddr), .unload_rows(urows), .unload_busy(busy),
        .bram_c_clk(c_clk), .bram_c_en(c_en), .bram_c_we(c_we), .bram_c_addr(c_addr),
        .bram_c_wrdata(c_din), .bram_c_rddata(c_dout),
        .m_axis_tdata(tdata), .m_axis_tkeep(tkeep), .m_axis_tlast(tlast),
        .m_axis_tvalid(tvalid), .m_axis_tready(tready));

    axis_slave_bfm #(.W(RW)) u_sink (.aclk(clk), .tdata(tdata), .tkeep(tkeep), .tlast(tlast),
                                     .tvalid(tvalid), .tready(tready));

    int errors = 0, checks = 0;

    task automatic unload(input int a, input int n, input string name);
        int t = 0, bad = 0;
        u_sink.clear();
        @(negedge clk);  uaddr = a;  urows = n;  go = 1;
        @(negedge clk);  go = 0;
        while ((busy || u_sink.count < n) && t < 5000) begin @(negedge clk); t++; end
        checks++;
        if (u_sink.count != n) begin
            bad++;  $display("    received %0d beats, expected %0d", u_sink.count, n);
        end
        for (int r = 0; r < u_sink.count && r < n; r++) begin
            checks += 3;
            if (u_sink.data[r] !== bram_c.mem[a + r]) bad++;
            if (u_sink.keep[r] !== '1) bad++;
            if (u_sink.last[r] !== (r == n - 1)) bad++;
        end
        checks++;
        if (busy) begin bad++; $display("    busy still high"); end
        errors += bad;
        if (bad == 0) $display("  PASS  %s", name);
        else          $display("  FAIL  %s  (%0d errors)", name, bad);
    endtask

    initial begin
        $display("=== tb_mm_axis_unloader : Matrix C BRAM -> DMA stream ===");
        repeat (3) @(negedge clk);              // after the model's own zero fill
        for (int r = 0; r < DEPTH; r++)
            for (int l = 0; l < N; l++)
                bram_c.mem[r][l*DW +: DW] = r*8 + l;
        aresetn = 1;

        u_sink.ready_pct = 60;
        unload(7, 12, "12 rows from row 7, random back-pressure, TLAST on last");
        u_sink.ready_pct = 100;
        unload(DEPTH - 1, 1, "1 row from the top row");
        unload(0, 64, "64 rows, TREADY always high");

        if (errors == 0) $display("RESULT: PASS  (%0d checks)", checks);
        else             $display("RESULT: FAIL  (%0d errors / %0d checks)", errors, checks);
        $finish;
    end
endmodule
