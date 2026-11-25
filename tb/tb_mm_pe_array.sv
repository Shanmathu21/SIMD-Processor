`timescale 1ns/1ps
// ============================================================================
// tb_mm_pe_array (v2) - outer-product PE array with shadow registers
//   Several output tiles are streamed BACK TO BACK (K = 8, 16, 24, 8).
//   After each tile_ready the 8 shadow rows are read out during the next
//   8 clocks - while the array already accumulates the next tile - exactly
//   as the sequencer does. Every C value is compared with a reference.
// ============================================================================
module tb_mm_pe_array;
    localparam int N = 8, DW = 16, AW = 48, NT = 4;
    localparam int KS [0:NT-1] = '{8, 16, 24, 8};

    logic clk = 1'b0, aresetn = 1'b0;
    always #4 clk = ~clk;

    logic [N*DW-1:0] a_vec = '0, b_vec = '0;
    logic            mac_v = 0, mac_first = 0, mac_last = 0;
    int              rr = 0, tcur = 0, bad_t = 0;
    logic            rd_act = 0;
    wire  [2:0]      rd_row = rr[2:0];
    wire  [N*AW-1:0] row_acc;
    wire             tile_ready;

    mm_pe_array #(.N(N), .DW(DW), .AW(AW)) dut (
        .aclk(clk), .aresetn(aresetn), .a_vec(a_vec), .b_vec(b_vec),
        .mac_v(mac_v), .mac_first(mac_first), .mac_last(mac_last),
        .pe_rd_row(rd_row), .row_acc(row_acc), .tile_ready(tile_ready),
        // v2.5 vector lanes not used in this test (MMUL path only)
        .vmode(1'b0), .lane_v(1'b0), .lane_x('0), .lane_b('0), .lane_c('0),
        .lane_res(), .lane_res_v());

    int errors = 0, checks = 0;
    logic signed [DW-1:0] A [0:NT-1][0:N-1][0:23];    // A[t][i][k]
    logic signed [DW-1:0] B [0:NT-1][0:23][0:N-1];    // B[t][k][j]
    longint C [0:NT-1][0:N-1][0:N-1];

    // read-out checker: tile_ready -> next 8 clocks read rows 0..7 of the shadow
    // registers (sampled at the clock edge, as write_back does), while the array
    // already accumulates the next tile
    always @(posedge clk) begin
        if (rd_act) begin
            for (int j = 0; j < N; j++) begin
                checks++;
                if ($signed(row_acc[j*AW +: AW]) !== C[tcur][rr][j]) begin
                    bad_t++;
                    if (bad_t <= 3) $display("    tile %0d C[%0d][%0d] got %0d exp %0d", tcur, rr, j,
                                             $signed(row_acc[j*AW +: AW]), C[tcur][rr][j]);
                end
            end
            if (rr == N-1) begin
                if (bad_t == 0) $display("  PASS  tile %0d (K=%0d) read from shadow while the next tile computes", tcur, KS[tcur]);
                else            $display("  FAIL  tile %0d (%0d wrong)", tcur, bad_t);
                errors += bad_t;
                bad_t  = 0;
                tcur  <= tcur + 1;
                rd_act <= 1'b0;
            end
            rr <= rr + 1;
        end
        if (tile_ready) begin
            rd_act <= 1'b1;
            rr     <= 0;
        end
    end

    initial begin
        $display("=== tb_mm_pe_array v2 : outer product, back-to-back tiles, shadow read-out ===");
        for (int t = 0; t < NT; t++) begin
            for (int i = 0; i < N; i++) for (int k = 0; k < KS[t]; k++) A[t][i][k] = $urandom_range(0, 65535) - 32768;
            for (int k = 0; k < KS[t]; k++) for (int j = 0; j < N; j++) B[t][k][j] = $urandom_range(0, 65535) - 32768;
            for (int i = 0; i < N; i++) for (int j = 0; j < N; j++) begin
                C[t][i][j] = 0;
                for (int k = 0; k < KS[t]; k++) C[t][i][j] += longint'(A[t][i][k]) * B[t][k][j];
            end
        end
        repeat (3) @(negedge clk);
        aresetn = 1;
        repeat (2) @(negedge clk);

        fork
            // ---- feed: all tiles back to back, one k per clock
            begin
                for (int t = 0; t < NT; t++)
                    for (int k = 0; k < KS[t]; k++) begin
                        @(negedge clk);
                        mac_v = 1;  mac_first = (k == 0);  mac_last = (k == KS[t] - 1);
                        for (int i = 0; i < N; i++) a_vec[i*DW +: DW] = A[t][i][k];
                        for (int j = 0; j < N; j++) b_vec[j*DW +: DW] = B[t][k][j];
                    end
                @(negedge clk);  mac_v = 0;  mac_first = 0;  mac_last = 0;
            end
            // ---- read-out: like the sequencer, the clock after tile_ready read rows 0..7
            wait (tcur == NT);
        join

        if (errors == 0) $display("RESULT: PASS  (%0d checks)", checks);
        else             $display("RESULT: FAIL  (%0d errors / %0d checks)", errors, checks);
        $finish;
    end

    initial begin
        #200us;
        $display("RESULT: FAIL  (timeout)");
        $finish;
    end
endmodule
