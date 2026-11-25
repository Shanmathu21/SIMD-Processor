`timescale 1ns/1ps
// ============================================================================
// tb_mm_writeback - unit test of mm_writeback
//   Q15 mode : round half up, >>15, saturate      raw mode : saturate only
//   checks BRAM write port (en, we, addr, data), sticky sat flag, clear.
//   v2: the row reaches BRAM C three clocks after wb_v (3-stage pipeline).
// ============================================================================
module tb_mm_writeback;
    localparam int N = 8, DW = 16, AW = 48, QF = 15, DEPTH = 512, AB = 9;

    logic clk = 1'b0, aresetn = 1'b0;
    always #5 clk = ~clk;

    logic            start = 0, qshift = 0, wb_v = 0;
    logic [AB-1:0]   wb_addr = '0;
    logic [N*AW-1:0] row_acc = '0;
    wire             sat, c_clk, c_en;
    wire  [0:0]      c_we;
    wire  [AB-1:0]   c_addr;
    wire  [N*DW-1:0] c_din;

    mm_writeback #(.N(N), .DW(DW), .AW(AW), .QF(QF), .DEPTH(DEPTH)) dut (
        .aclk(clk), .aresetn(aresetn), .start(start), .qshift(qshift),
        .wb_v(wb_v), .wb_addr(wb_addr), .row_acc(row_acc), .sat(sat),
        .bram_c_clk(c_clk), .bram_c_en(c_en), .bram_c_we(c_we), .bram_c_addr(c_addr),
        .bram_c_wrdata(c_din), .bram_c_rddata('0),
        // v2.4 vector_unit port share: idle in this unit test
        .vu_c_en(1'b0), .vu_c_we(1'b0), .vu_c_addr('0), .vu_c_wdata('0), .c_rddata());

    int errors = 0, checks = 0;

    function automatic logic signed [DW-1:0] model(input longint x, input bit q, output bit s);
        longint r = q ? ((x + (64'sd1 <<< (QF-1))) >>> QF) : x;
        s = 0;
        if (r > 32767)  begin s = 1; return 16'sh7FFF; end
        if (r < -32768) begin s = 1; return 16'sh8000; end
        return r[DW-1:0];
    endfunction

    // drive one row, check the BRAM write three clocks later
    task automatic row(input int addr, input bit q, input longint x [0:N-1], input string name);
        logic signed [DW-1:0] e [0:N-1];
        bit s, any_s = 0;
        int bad = 0;
        @(negedge clk);
        wb_v = 1;  wb_addr = addr;  qshift = q;
        for (int l = 0; l < N; l++) begin
            row_acc[l*AW +: AW] = x[l];
            e[l] = model(x[l], q, s);
            any_s |= s;
        end
        @(negedge clk);  wb_v = 0;
        repeat (2) @(negedge clk);
        checks++;
        if (c_en !== 1'b1 || c_we !== 1'b1 || c_addr !== addr) begin
            bad++;  $display("    port: en=%b we=%b addr=%0d", c_en, c_we, c_addr);
        end
        for (int l = 0; l < N; l++) begin
            checks++;
            if ($signed(c_din[l*DW +: DW]) !== e[l]) begin
                bad++;
                $display("    lane %0d: x=%0d got %0d exp %0d", l, x[l], $signed(c_din[l*DW +: DW]), e[l]);
            end
        end
        @(negedge clk);
        checks++;
        if (c_en !== 1'b0) begin bad++; $display("    write enable stuck high"); end
        if (any_s) begin
            checks++;
            if (sat !== 1'b1) begin bad++; $display("    sat flag not set"); end
        end
        errors += bad;
        if (bad == 0) $display("  PASS  %s", name);
        else          $display("  FAIL  %s", name);
    endtask

    longint v [0:N-1];

    initial begin
        $display("=== tb_mm_writeback : round / shift / saturate -> BRAM C ===");
        repeat (3) @(negedge clk);
        aresetn = 1;

        // Q15 rounding: 0.5 LSB cases
        v = '{16384, 16383, -16384, -16385, 49152, -49152, 0, 32768};
        row(10, 1, v, "Q15 round half up (+/-0.5, +/-1.5)");
        checks++;
        if (sat !== 1'b0) begin errors++; $display("  FAIL  sat set without saturation"); end

        // Q15 normal values
        v = '{(64'sd1000 <<< 15), (-64'sd1000 <<< 15), (64'sd32767 <<< 15), (-64'sd32768 <<< 15),
              (64'sd12345 <<< 15) + 100, (-64'sd7 <<< 15) - 20000, 64'sd1, -64'sd1};
        row(511, 1, v, "Q15 full range, top BRAM row");

        // Q15 saturation both ends
        v = '{(64'sd32768 <<< 15), (-64'sd32769 <<< 15), 64'sd1 <<< 40, -(64'sd1 <<< 40),
              0, 0, 0, 0};
        row(3, 1, v, "Q15 saturation +/- (sets sat)");

        // start clears sat
        @(negedge clk);  start = 1;  @(negedge clk);  start = 0;
        checks++;
        if (sat !== 1'b0) begin errors++; $display("  FAIL  start did not clear sat"); end
        else $display("  PASS  start clears sat");

        // raw mode
        v = '{-5, 5, 32767, -32768, 32768, -32769, 100000, -100000};
        row(0, 0, v, "raw mode (no shift) saturate");

        if (errors == 0) $display("RESULT: PASS  (%0d checks)", checks);
        else             $display("RESULT: FAIL  (%0d errors / %0d checks)", errors, checks);
        $finish;
    end
endmodule
