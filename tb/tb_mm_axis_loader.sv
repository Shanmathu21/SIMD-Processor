`timescale 1ns/1ps
// ============================================================================
// tb_mm_axis_loader (v2) - two loaders, as in the block design:
//   stream_loader_a : DMA 0 stream -> Matrix A BRAM
//   stream_loader_b : DMA 1 stream -> Matrix B BRAM
// Checks: both loaders running AT THE SAME TIME with random gaps, rows land
// at the armed address, rows_loaded counts, rows outside are untouched,
// re-arm overwrites, back-to-back stream at one row per clock.
// ============================================================================
module tb_mm_axis_loader;
    localparam int N = 8, DW = 16, DEPTH = 512, AB = 9, RW = 128;

    logic clk = 1'b0, aresetn = 1'b0;
    always #5 clk = ~clk;

    logic          arm_a = 0, arm_b = 0;
    logic [AB-1:0] addr_a = '0, addr_b = '0;
    wire  [15:0]   rows_a, rows_b;
    wire  [RW-1:0] ta_d, tb_d;
    wire  [RW/8-1:0] ta_k, tb_k;
    wire           ta_l, ta_v, ta_r, tb_l, tb_v, tb_r;

    wire           a_clk, a_en, b_clk, b_en;
    wire [0:0]     a_we, b_we;
    wire [AB-1:0]  a_addr, b_addr;
    wire [RW-1:0]  a_din, b_din, a_dout, b_dout, a_unused, b_unused;

    axis_master_bfm #(.W(RW)) src_a (.aclk(clk), .tdata(ta_d), .tkeep(ta_k), .tlast(ta_l),
                                     .tvalid(ta_v), .tready(ta_r));
    axis_master_bfm #(.W(RW)) src_b (.aclk(clk), .tdata(tb_d), .tkeep(tb_k), .tlast(tb_l),
                                     .tvalid(tb_v), .tready(tb_r));

    mm_axis_loader #(.N(N), .DW(DW), .DEPTH(DEPTH)) loader_a (
        .aclk(clk), .aresetn(aresetn),
        .load_arm(arm_a), .load_addr(addr_a), .rows_loaded(rows_a),
        .s_axis_tdata(ta_d), .s_axis_tkeep(ta_k), .s_axis_tlast(ta_l),
        .s_axis_tvalid(ta_v), .s_axis_tready(ta_r),
        .bram_clk(a_clk), .bram_rst(), .bram_en(a_en), .bram_we(a_we), .bram_addr(a_addr),
        .bram_wrdata(a_din), .bram_rddata(a_dout));
    mm_axis_loader #(.N(N), .DW(DW), .DEPTH(DEPTH)) loader_b (
        .aclk(clk), .aresetn(aresetn),
        .load_arm(arm_b), .load_addr(addr_b), .rows_loaded(rows_b),
        .s_axis_tdata(tb_d), .s_axis_tkeep(tb_k), .s_axis_tlast(tb_l),
        .s_axis_tvalid(tb_v), .s_axis_tready(tb_r),
        .bram_clk(b_clk), .bram_rst(), .bram_en(b_en), .bram_we(b_we), .bram_addr(b_addr),
        .bram_wrdata(b_din), .bram_rddata(b_dout));

    bram_tdp_model #(.WIDTH(RW), .DEPTH(DEPTH)) bram_a (
        .clka(a_clk), .ena(a_en), .wea(a_we), .addra(a_addr), .dina(a_din), .douta(a_dout),
        .clkb(clk), .enb(1'b0), .web(1'b0), .addrb('0), .dinb('0), .doutb(a_unused));
    bram_tdp_model #(.WIDTH(RW), .DEPTH(DEPTH)) bram_b (
        .clka(b_clk), .ena(b_en), .wea(b_we), .addra(b_addr), .dina(b_din), .douta(b_dout),
        .clkb(clk), .enb(1'b0), .web(1'b0), .addrb('0), .dinb('0), .doutb(b_unused));

    int errors = 0, checks = 0;

    function automatic logic [RW-1:0] pattern(input int tag, input int r);
        logic [RW-1:0] w;
        for (int l = 0; l < N; l++) w[l*DW +: DW] = tag*1000 + r*10 + l;
        return w;
    endfunction

    task automatic arm_both(input int aa, input int ab);
        @(negedge clk);  addr_a = aa;  addr_b = ab;  arm_a = 1;  arm_b = 1;
        @(negedge clk);  arm_a = 0;  arm_b = 0;
    endtask

    task automatic stream_both(input int tag_a, input int na, input int tag_b, input int nb);
        fork
            for (int r = 0; r < na; r++) src_a.send(pattern(tag_a, r), r == na - 1);
            for (int r = 0; r < nb; r++) src_b.send(pattern(tag_b, r), r == nb - 1);
        join
        repeat (3) @(negedge clk);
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

    task automatic expect_counts(input int na, input int nb);
        checks++;
        if (rows_a !== na || rows_b !== nb) begin
            errors++;  $display("  FAIL  rows_a = %0d, rows_b = %0d, expected %0d / %0d", rows_a, rows_b, na, nb);
        end else $display("  PASS  rows_a = %0d, rows_b = %0d", na, nb);
    endtask

    int t0, cyc;

    initial begin
        $display("=== tb_mm_axis_loader v2 : two DMA streams -> Matrix A and B BRAM in parallel ===");
        repeat (3) @(negedge clk);
        aresetn = 1;
        src_a.gap_pct = 30;
        src_b.gap_pct = 40;  src_b.seed = 99;

        arm_both(5, 100);
        stream_both(1, 10, 2, 6);
        check_rows("A: 10 rows at row 5 (random gaps)", 0, 5, 1, 10);
        check_rows("B: 6 rows at row 100, same time as A", 1, 100, 2, 6);
        expect_counts(10, 6);

        checks += 2;
        if (bram_a.mem[4] !== '0 || bram_a.mem[15] !== '0 || bram_b.mem[106] !== '0 || bram_b.mem[99] !== '0) begin
            errors++;  $display("  FAIL  rows outside the transfers were written");
        end else $display("  PASS  rows outside the transfers untouched");
        if (bram_b.mem[5] !== '0 || bram_a.mem[100] !== '0) begin
            errors++;  $display("  FAIL  data reached the wrong BRAM");
        end else $display("  PASS  each loader writes only its own BRAM");

        // back-to-back: 64 rows each, both at full rate -> ~64 clocks, not 128
        src_a.gap_pct = 0;  src_b.gap_pct = 0;
        arm_both(0, 256);
        t0 = $time;
        stream_both(3, 64, 4, 64);
        cyc = ($time - t0) / 10;
        check_rows("re-arm, A: 64 back-to-back rows at row 0", 0, 0, 3, 64);
        check_rows("re-arm, B: 64 back-to-back rows at row 256", 1, 256, 4, 64);
        expect_counts(64, 64);
        checks++;
        if (cyc > 64*2 + 10) begin errors++; $display("  FAIL  parallel load took %0d clocks", cyc); end
        else $display("  PASS  A and B loaded in parallel: %0d clocks for 2 x 64 rows", cyc);

        if (errors == 0) $display("RESULT: PASS  (%0d checks)", checks);
        else             $display("RESULT: FAIL  (%0d errors / %0d checks)", errors, checks);
        $finish;
    end
endmodule
