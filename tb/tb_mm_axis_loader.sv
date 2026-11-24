`timescale 1ns/1ps
// ============================================================================
// tb_mm_axis_loader - unit test of mm_axis_loader with two BRAM models
//   stream 10 rows -> Matrix A BRAM at row 5   (random gaps in TVALID)
//   stream  6 rows -> Matrix B BRAM at row 100
//   re-arm and overwrite A at row 0 ; check rows_loaded and untouched rows
// ============================================================================
module tb_mm_axis_loader;
    localparam int N = 8, DW = 16, DEPTH = 512, AB = 9, RW = 128;

    logic clk = 1'b0, aresetn = 1'b0;
    always #5 clk = ~clk;

    logic          arm = 0, dest = 0;
    logic [AB-1:0] laddr = '0;
    wire  [15:0]   rows_loaded;
    wire  [RW-1:0] tdata;
    wire  [RW/8-1:0] tkeep;
    wire           tlast, tvalid, tready;

    wire           aA_clk, aA_en, bA_clk, bA_en;
    wire [0:0]     aA_we, bA_we;
    wire [AB-1:0]  aA_addr, bA_addr;
    wire [RW-1:0]  aA_din, bA_din, aA_dout, bA_dout, a_unused, b_unused;

    axis_master_bfm #(.W(RW)) u_src (.aclk(clk), .tdata(tdata), .tkeep(tkeep), .tlast(tlast),
                                     .tvalid(tvalid), .tready(tready));

    mm_axis_loader #(.N(N), .DW(DW), .DEPTH(DEPTH)) dut (
        .aclk(clk), .aresetn(aresetn),
        .load_arm(arm), .load_addr(laddr), .load_dest(dest), .rows_loaded(rows_loaded),
        .s_axis_tdata(tdata), .s_axis_tkeep(tkeep), .s_axis_tlast(tlast),
        .s_axis_tvalid(tvalid), .s_axis_tready(tready),
        .bram_a_clk(aA_clk), .bram_a_en(aA_en), .bram_a_we(aA_we), .bram_a_addr(aA_addr),
        .bram_a_wrdata(aA_din), .bram_a_rddata(aA_dout),
        .bram_b_clk(bA_clk), .bram_b_en(bA_en), .bram_b_we(bA_we), .bram_b_addr(bA_addr),
        .bram_b_wrdata(bA_din), .bram_b_rddata(bA_dout));

    bram_tdp_model #(.WIDTH(RW), .DEPTH(DEPTH)) bram_a (
        .clka(aA_clk), .ena(aA_en), .wea(aA_we), .addra(aA_addr), .dina(aA_din), .douta(aA_dout),
        .clkb(clk), .enb(1'b0), .web(1'b0), .addrb('0), .dinb('0), .doutb(a_unused));
    bram_tdp_model #(.WIDTH(RW), .DEPTH(DEPTH)) bram_b (
        .clka(bA_clk), .ena(bA_en), .wea(bA_we), .addra(bA_addr), .dina(bA_din), .douta(bA_dout),
        .clkb(clk), .enb(1'b0), .web(1'b0), .addrb('0), .dinb('0), .doutb(b_unused));

    int errors = 0, checks = 0;
    logic [RW-1:0] rowv [0:31];

    function automatic logic [RW-1:0] pattern(input int tag, input int r);
        logic [RW-1:0] w;
        for (int l = 0; l < N; l++) w[l*DW +: DW] = tag*1000 + r*10 + l;
        return w;
    endfunction

    task automatic arm_to(input bit d, input int a);
        @(negedge clk);  dest = d;  laddr = a;  arm = 1;
        @(negedge clk);  arm = 0;
    endtask

    task automatic stream(input int tag, input int nrows);
        for (int r = 0; r < nrows; r++) u_src.send(pattern(tag, r), r == nrows - 1);
        repeat (3) @(negedge clk);               // last write lands in BRAM
    endtask

    task automatic check_rows(input string name, input bit is_b, input int base, input int tag, input int nrows);
        int bad = 0;
        for (int r = 0; r < nrows; r++) begin
            checks++;
            if ((is_b ? bram_b.mem[base + r] : bram_a.mem[base + r]) !== pattern(tag, r)) bad++;
        end
        errors += bad;
        if (bad == 0) $display("  PASS  %s", name);
        else          $display("  FAIL  %s  (%0d rows wrong)", name, bad);
    endtask

    task automatic expect_count(input int n);
        checks++;
        if (rows_loaded !== n) begin
            errors++;  $display("  FAIL  rows_loaded = %0d, expected %0d", rows_loaded, n);
        end else $display("  PASS  rows_loaded = %0d", n);
    endtask

    initial begin
        $display("=== tb_mm_axis_loader : DMA stream -> Matrix A / B BRAM ===");
        repeat (3) @(negedge clk);
        aresetn = 1;
        u_src.gap_pct = 30;

        arm_to(0, 5);   stream(1, 10);
        check_rows("10 rows into A at row 5 (random gaps)", 0, 5, 1, 10);
        expect_count(10);

        arm_to(1, 100); stream(2, 6);
        check_rows("6 rows into B at row 100", 1, 100, 2, 6);
        expect_count(6);

        checks += 3;
        if (bram_a.mem[4] !== '0 || bram_a.mem[15] !== '0 || bram_b.mem[106] !== '0) begin
            errors++;  $display("  FAIL  rows outside the transfer were written");
        end else $display("  PASS  rows outside the transfers untouched");
        checks++;
        if (bram_b.mem[5] !== '0 || bram_a.mem[100] !== '0) begin
            errors++;  $display("  FAIL  data went to the wrong BRAM");
        end else $display("  PASS  destination select A / B");

        u_src.gap_pct = 0;
        arm_to(0, 0);   stream(3, 16);
        check_rows("re-arm, 16 back-to-back rows into A at row 0", 0, 0, 3, 16);
        expect_count(16);

        if (errors == 0) $display("RESULT: PASS  (%0d checks)", checks);
        else             $display("RESULT: FAIL  (%0d errors / %0d checks)", errors, checks);
        $finish;
    end
endmodule
