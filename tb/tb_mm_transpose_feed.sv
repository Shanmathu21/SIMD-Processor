`timescale 1ns/1ps
// ============================================================================
// tb_mm_transpose_feed - unit test of the operand feed / transpose block
//   ta = 0 : rows of 8x8 A blocks in -> columns out, one per clock,
//            several blocks back to back (double buffer)
//   ta = 1 : rows pass straight through
//   B rows and the mac_v / first / last flags come out with the SAME delay
// ============================================================================
module tb_mm_transpose_feed;
    localparam int N = 8, DW = 16, RW = 128, LAT = N + 1, NBLK = 5;

    logic clk = 1'b0, aresetn = 1'b0;
    always #4 clk = ~clk;

    logic          ta = 0, in_v = 0, in_first = 0, in_last = 0;
    logic [2:0]    in_pos = 0;
    logic [RW-1:0] a_row = '0, b_row = '0;
    wire  [RW-1:0] a_vec, b_vec;
    wire           mac_v, mac_first, mac_last;

    mm_transpose_feed #(.N(N), .DW(DW)) dut (
        .aclk(clk), .aresetn(aresetn), .ta(ta),
        .in_v(in_v), .in_pos(in_pos), .in_first(in_first), .in_last(in_last),
        .a_row(a_row), .b_row(b_row),
        .a_vec(a_vec), .b_vec(b_vec), .mac_v(mac_v), .mac_first(mac_first), .mac_last(mac_last));

    int errors = 0, checks = 0;
    logic [DW-1:0] blk [0:NBLK-1][0:N-1][0:N-1];     // blk[b][row][lane]
    logic [RW-1:0] brow[0:NBLK*N-1];

    // expected output in slot s (= block s/N, column s%N)
    function automatic logic [RW-1:0] exp_a(input int s, input bit t);
        logic [RW-1:0] w;
        int b = s / N, c = s % N;
        for (int i = 0; i < N; i++) w[i*DW +: DW] = t ? blk[b][c][i] : blk[b][i][c];
        return w;
    endfunction

    task automatic run(input bit t, input string name);
        int bad = 0, got = 0;
        for (int b = 0; b < NBLK; b++)
            for (int r = 0; r < N; r++) begin
                for (int l = 0; l < N; l++) blk[b][r][l] = $urandom;
                brow[b*N + r] = {$urandom, $urandom, $urandom, $urandom};
            end
        ta = t;
        fork
            // ---- driver: NBLK blocks, one row per clock, no gaps
            begin
                for (int s = 0; s < NBLK*N; s++) begin
                    @(negedge clk);
                    in_v = 1;  in_pos = s % N;  in_first = (s == 0);  in_last = (s == NBLK*N - 1);
                    for (int l = 0; l < N; l++) a_row[l*DW +: DW] = blk[s/N][s%N][l];
                    b_row = brow[s];
                end
                @(negedge clk);  in_v = 0;  in_first = 0;  in_last = 0;
            end
            // ---- checker: count output slots
            begin
                int s = 0, wait_clk = 0;
                while (s < NBLK*N && wait_clk < 200) begin
                    @(posedge clk);  #1;
                    wait_clk++;
                    if (mac_v) begin
                        checks += 3;
                        if (a_vec !== exp_a(s, t)) begin
                            bad++;  if (bad <= 3) $display("    slot %0d: a_vec wrong", s);
                        end
                        if (b_vec !== brow[s]) begin
                            bad++;  if (bad <= 3) $display("    slot %0d: b_vec misaligned", s);
                        end
                        if (mac_first !== (s == 0) || mac_last !== (s == NBLK*N - 1)) begin
                            bad++;  $display("    slot %0d: first/last flags misaligned", s);
                        end
                        s++;
                    end
                end
                got = s;
            end
        join
        checks++;
        if (got != NBLK*N) begin bad++; $display("    only %0d of %0d output slots", got, NBLK*N); end
        errors += bad;
        if (bad == 0) $display("  PASS  %s (%0d columns)", name, got);
        else          $display("  FAIL  %s", name);
    endtask

    initial begin
        $display("=== tb_mm_transpose_feed : A rows -> A columns, B and flags aligned ===");
        repeat (3) @(negedge clk);
        aresetn = 1;
        repeat (2) @(negedge clk);
        run(0, "ta=0: 5 blocks back to back, transposed, double buffer");
        repeat (12) @(negedge clk);
        run(1, "ta=1: A rows passed straight through");
        repeat (12) @(negedge clk);
        run(0, "ta=0 again after ta=1");
        if (errors == 0) $display("RESULT: PASS  (%0d checks)", checks);
        else             $display("RESULT: FAIL  (%0d errors / %0d checks)", errors, checks);
        $finish;
    end
endmodule
