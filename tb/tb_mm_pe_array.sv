`timescale 1ns/1ps
// ============================================================================
// tb_mm_pe_array - unit test of mm_lutram_buf + mm_pe_array
//
//  1. LUTRAM pre-skew: after writing a tile, PE(i,j) must see
//     A[i][k] and B[k][j] with k = -(i+j) mod N             (normal and TA)
//  2. One K step (fire + 8 MAC clocks)      : C = A0*B0
//  3. Same with A written transposed (TA)   : C = A0*B0
//  4. Two K steps back to back (ping, pong) : C = A0*B0 + A1*B1
// The control timing is the same as mm_tile_ctrl produces.
// ============================================================================
module tb_mm_pe_array;
    localparam int N = 8, DW = 16, AW = 48, SLOTS = 32;
    localparam int LB = $clog2(N), SB = $clog2(SLOTS), RW = N*DW;

    logic clk = 1'b0, aresetn = 1'b0;
    always #5 clk = ~clk;

    logic          wr_v = 0, wr_ta = 0;
    logic [LB-1:0] wr_row = 0;
    logic [SB-1:0] wr_slot = 0, rd_slot = 0;
    logic [RW-1:0] wr_a = '0, wr_b = '0;
    wire  [N*N*DW-1:0] a_all, b_all;
    logic          fire = 0, shift = 0, mac_v = 0, mac_first = 0;
    logic [LB-1:0] rd_row = 0;
    wire  [N*AW-1:0] row_acc;
    wire           busy;

    mm_lutram_buf #(.N(N), .DW(DW), .SLOTS(SLOTS)) u_lut (
        .aclk(clk), .lut_wr_v(wr_v), .lut_wr_row(wr_row), .lut_wr_slot(wr_slot),
        .lut_wr_ta(wr_ta), .lut_wr_a(wr_a), .lut_wr_b(wr_b),
        .lut_rd_slot(rd_slot), .a_all(a_all), .b_all(b_all));

    mm_pe_array #(.N(N), .DW(DW), .AW(AW)) u_arr (
        .aclk(clk), .aresetn(aresetn), .a_all(a_all), .b_all(b_all),
        .pe_fire(fire), .pe_shift(shift), .pe_mac_v(mac_v), .pe_mac_first(mac_first),
        .pe_rd_row(rd_row), .row_acc(row_acc), .pe_busy(busy));

    logic signed [DW-1:0] A0 [0:N-1][0:N-1], B0 [0:N-1][0:N-1];
    logic signed [DW-1:0] A1 [0:N-1][0:N-1], B1 [0:N-1][0:N-1];
    longint               EXP [0:N-1][0:N-1];
    int errors = 0, checks = 0, seed = 5;

    function automatic int rnd(input int lo, input int hi);
        return lo + (($random(seed) & 32'h7FFF_FFFF) % (hi - lo + 1));
    endfunction

    // write one tile (N rows of A and B) into a LUTRAM slot
    task automatic write_tile(input int slot, input bit ta, input int which);
        for (int r = 0; r < N; r++) begin
            @(negedge clk);
            wr_v = 1;  wr_row = r;  wr_slot = slot;  wr_ta = ta;
            for (int e = 0; e < N; e++) begin
                if (which == 0) begin
                    wr_a[e*DW +: DW] = ta ? A0[e][r] : A0[r][e];   // TA: row r of A^T
                    wr_b[e*DW +: DW] = B0[r][e];
                end else begin
                    wr_a[e*DW +: DW] = ta ? A1[e][r] : A1[r][e];
                    wr_b[e*DW +: DW] = B1[r][e];
                end
            end
        end
        @(negedge clk);  wr_v = 0;
    endtask

    // check the Cannon pre-skew directly at the LUTRAM outputs
    task automatic check_skew(input int slot, input int which, input string name);
        int bad = 0, k;
        @(negedge clk);  rd_slot = slot;  #1;
        for (int i = 0; i < N; i++)
            for (int j = 0; j < N; j++) begin
                k = (N - ((i + j) % N)) % N;
                checks++;
                if ($signed(a_all[(i*N+j)*DW +: DW]) !== (which ? A1[i][k] : A0[i][k]) ||
                    $signed(b_all[(i*N+j)*DW +: DW]) !== (which ? B1[k][j] : B0[k][j])) begin
                    bad++;  errors++;
                end
            end
        if (bad == 0) $display("  PASS  %s", name);
        else          $display("  FAIL  %s  (%0d PEs wrong)", name, bad);
    endtask

    // fire + N MAC clocks per step, next step fired on the last MAC clock
    task automatic run_steps(input int nsteps, input int s0, input int s1);
        @(negedge clk);
        rd_slot = s0;  fire = 1;  mac_v = 0;  shift = 0;  mac_first = 0;
        for (int st = 0; st < nsteps; st++)
            for (int t = 0; t < N; t++) begin
                @(negedge clk);
                fire = 0;  mac_v = 1;  mac_first = (st == 0 && t == 0);  shift = (t < N-1);
                if (t == N-1 && st + 1 < nsteps) begin
                    fire = 1;  shift = 0;  rd_slot = s1;
                end
            end
        @(negedge clk);  fire = 0;  mac_v = 0;  shift = 0;  mac_first = 0;
        repeat (3) @(negedge clk);
    endtask

    task automatic check_c(input string name);
        int bad = 0;
        for (int i = 0; i < N; i++) begin
            @(negedge clk);  rd_row = i;  #1;
            for (int j = 0; j < N; j++) begin
                checks++;
                if ($signed(row_acc[j*AW +: AW]) !== EXP[i][j]) begin
                    bad++;  errors++;
                    if (bad <= 3) $display("    C[%0d][%0d] got %0d exp %0d", i, j,
                                           $signed(row_acc[j*AW +: AW]), EXP[i][j]);
                end
            end
        end
        if (bad == 0) $display("  PASS  %s", name);
        else          $display("  FAIL  %s  (%0d / %0d wrong)", name, bad, N*N);
    endtask

    task automatic golden(input bit two_steps);
        for (int i = 0; i < N; i++)
            for (int j = 0; j < N; j++) begin
                EXP[i][j] = 0;
                for (int k = 0; k < N; k++) begin
                    EXP[i][j] += longint'(A0[i][k]) * B0[k][j];
                    if (two_steps) EXP[i][j] += longint'(A1[i][k]) * B1[k][j];
                end
            end
    endtask

    initial begin
        $display("=== tb_mm_pe_array : LUTRAM ping/pong + 8x8 Cannon array ===");
        for (int i = 0; i < N; i++)
            for (int j = 0; j < N; j++) begin
                A0[i][j] = rnd(-3000, 3000);  B0[i][j] = rnd(-3000, 3000);
                A1[i][j] = rnd(-3000, 3000);  B1[i][j] = rnd(-3000, 3000);
            end
        repeat (4) @(negedge clk);
        aresetn = 1;

        write_tile(0, 0, 0);
        check_skew(0, 0, "LUTRAM pre-skew, normal A");
        golden(0);
        run_steps(1, 0, 0);
        check_c("one K step   C = A0*B0");

        write_tile(3, 1, 0);
        check_skew(3, 0, "LUTRAM pre-skew, A written as A^T (TA)");
        run_steps(1, 3, 3);
        check_c("TA mode      C = A0*B0");

        write_tile(0, 0, 0);
        write_tile(1, 1, 1);
        golden(1);
        run_steps(2, 0, 1);
        check_c("ping + pong  C = A0*B0 + A1*B1 (back-to-back fire)");

        if (errors == 0) $display("RESULT: PASS  (%0d checks)", checks);
        else             $display("RESULT: FAIL  (%0d errors / %0d checks)", errors, checks);
        $finish;
    end
endmodule
