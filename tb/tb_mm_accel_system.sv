`timescale 1ns/1ps
// ============================================================================
// tb_mm_accel_system (v2) - whole PL datapath, driven like the software
//
//   bfm      (AXI-Lite) = Zynq PS writing/reading registers
//   dma_a    (stream)   = AXI DMA 0 (HP0) reading A from DDR
//   dma_b    (stream)   = AXI DMA 1 (HP2) reading B from DDR  - same time as A
//   dma_s2mm (stream)   = AXI DMA 0 writing C back to DDR
//
// Every case: stream A and B in parallel, set DIM/BASE/OPTIONS, START, wait
// for IRQ, stream C out, compare with a bit-exact golden model.
// The last case checks BRAM ping/pong: loading the next matrices and
// unloading the previous C while the array computes.
// ============================================================================
module tb_mm_accel_system;
    localparam int N = 8, DW = 16, DEPTH = 512, RW = 128, MAXE = 64*64;
    localparam logic [11:0] CTRL = 12'h00, STATUS = 12'h04, IRQ_EN = 12'h08, IRQ_STAT = 12'h0C,
                            DIM_M = 12'h10, DIM_N = 12'h14, DIM_K = 12'h18, A_BASE = 12'h1C,
                            B_BASE = 12'h20, C_BASE = 12'h24, OPTIONS = 12'h28, LOAD_B_ADDR = 12'h2C,
                            LOAD_A_ADDR = 12'h30, LOAD_A_COUNT = 12'h34, UNLOAD_ADDR = 12'h38,
                            UNLOAD_ROWS = 12'h3C, CYCLES = 12'h40, INFO = 12'h44,
                            LOAD_B_COUNT = 12'h48, HWCFG = 12'h4C;

    logic clk = 1'b0, aresetn = 1'b0;
    always #4 clk = ~clk;                                   // 125 MHz like FCLK_CLK0

    wire [11:0] awaddr, araddr;  wire [2:0] awprot, arprot;  wire [31:0] wdata, rdata;
    wire [3:0]  wstrb;  wire [1:0] bresp, rresp;
    wire awvalid, awready, wvalid, wready, bvalid, bready, arvalid, arready, rvalid, rready;
    wire [RW-1:0] a_tdata, b_tdata, m_tdata;  wire [RW/8-1:0] a_tkeep, b_tkeep, m_tkeep;
    wire a_tlast, a_tvalid, a_tready, b_tlast, b_tvalid, b_tready, m_tlast, m_tvalid, m_tready, irq;

    axil_master_bfm #(.AW(12)) bfm (
        .aclk(clk), .awaddr(awaddr), .awprot(awprot), .awvalid(awvalid), .awready(awready),
        .wdata(wdata), .wstrb(wstrb), .wvalid(wvalid), .wready(wready), .bresp(bresp),
        .bvalid(bvalid), .bready(bready), .araddr(araddr), .arprot(arprot), .arvalid(arvalid),
        .arready(arready), .rdata(rdata), .rresp(rresp), .rvalid(rvalid), .rready(rready));
    axis_master_bfm #(.W(RW)) dma_a (.aclk(clk), .tdata(a_tdata), .tkeep(a_tkeep),
        .tlast(a_tlast), .tvalid(a_tvalid), .tready(a_tready));
    axis_master_bfm #(.W(RW)) dma_b (.aclk(clk), .tdata(b_tdata), .tkeep(b_tkeep),
        .tlast(b_tlast), .tvalid(b_tvalid), .tready(b_tready));
    axis_slave_bfm #(.W(RW), .MAX(1024)) dma_s2mm (.aclk(clk), .tdata(m_tdata), .tkeep(m_tkeep),
        .tlast(m_tlast), .tvalid(m_tvalid), .tready(m_tready));

    mm_accel_sim_top #(.N(N), .DEPTH(DEPTH)) dut (
        .aclk(clk), .aresetn(aresetn),
        .s_axi_awaddr(awaddr), .s_axi_awprot(awprot), .s_axi_awvalid(awvalid), .s_axi_awready(awready),
        .s_axi_wdata(wdata), .s_axi_wstrb(wstrb), .s_axi_wvalid(wvalid), .s_axi_wready(wready),
        .s_axi_bresp(bresp), .s_axi_bvalid(bvalid), .s_axi_bready(bready),
        .s_axi_araddr(araddr), .s_axi_arprot(arprot), .s_axi_arvalid(arvalid), .s_axi_arready(arready),
        .s_axi_rdata(rdata), .s_axi_rresp(rresp), .s_axi_rvalid(rvalid), .s_axi_rready(rready),
        .sa_axis_tdata(a_tdata), .sa_axis_tkeep(a_tkeep), .sa_axis_tlast(a_tlast),
        .sa_axis_tvalid(a_tvalid), .sa_axis_tready(a_tready),
        .sb_axis_tdata(b_tdata), .sb_axis_tkeep(b_tkeep), .sb_axis_tlast(b_tlast),
        .sb_axis_tvalid(b_tvalid), .sb_axis_tready(b_tready),
        .m_axis_tdata(m_tdata), .m_axis_tkeep(m_tkeep), .m_axis_tlast(m_tlast),
        .m_axis_tvalid(m_tvalid), .m_axis_tready(m_tready), .irq(irq));

    // "DDR" images, row-major int16
    logic signed [DW-1:0] A  [0:MAXE-1];      // A (MxK) as the maths sees it
    logic signed [DW-1:0] DA [0:MAXE-1];      // what DMA 0 streams (A or A^T)
    logic signed [DW-1:0] DB [0:MAXE-1];      // what DMA 1 streams (B)
    logic signed [DW-1:0] CX [0:MAXE-1];      // expected C
    logic signed [DW-1:0] CX2[0:MAXE-1];      // expected C of the second ping/pong job
    int errors = 0, checks = 0, seed = 2026;
    logic [31:0] v;

    function automatic int rnd(input int lo, input int hi);
        return lo + (($random(seed) & 32'h7FFF_FFFF) % (hi - lo + 1));
    endfunction

    function automatic logic signed [DW-1:0] wbq(input longint x, input bit q, inout bit s);
        longint r = q ? ((x + 16384) >>> 15) : x;
        if (r > 32767)  begin s = 1; return 16'sh7FFF; end
        if (r < -32768) begin s = 1; return 16'sh8000; end
        return r[DW-1:0];
    endfunction

    // A, B random; expected result into CX (or CX2), DMA images into DA/DB
    task automatic make_job(input int M, input int NN, input int K, input bit ta, input bit q,
                            input int amp, input bit second, output bit any_sat);
        longint acc;
        bit s = 0;
        for (int i = 0; i < M*K;  i++) A[i]  = rnd(-amp, amp);
        for (int i = 0; i < K*NN; i++) DB[i] = rnd(-amp, amp);
        for (int i = 0; i < M; i++)
            for (int j = 0; j < NN; j++) begin
                acc = 0;
                for (int k = 0; k < K; k++) acc += longint'(A[i*K + k]) * DB[k*NN + j];
                if (second) CX2[i*NN + j] = wbq(acc, q, s);
                else        CX [i*NN + j] = wbq(acc, q, s);
            end
        for (int i = 0; i < M; i++)
            for (int k = 0; k < K; k++)
                if (ta) DA[k*M + i] = A[i*K + k];
                else    DA[i*K + k] = A[i*K + k];
        any_sat = s;
    endtask

    // DMA 0 streams DA into Matrix A BRAM while DMA 1 streams DB into Matrix B
    task automatic dma_load_ab(input int abase, input int nA, input int bbase, input int nB);
        int ra = nA / N, rb = nB / N;
        bfm.write(LOAD_A_ADDR, abase);
        bfm.write(LOAD_B_ADDR, bbase);
        fork
            begin
                logic [RW-1:0] w;
                for (int r = 0; r < ra; r++) begin
                    for (int l = 0; l < N; l++) w[l*DW +: DW] = DA[r*N + l];
                    dma_a.send(w, r == ra - 1);
                end
            end
            begin
                logic [RW-1:0] w;
                for (int r = 0; r < rb; r++) begin
                    for (int l = 0; l < N; l++) w[l*DW +: DW] = DB[r*N + l];
                    dma_b.send(w, r == rb - 1);
                end
            end
        join
        repeat (3) @(negedge clk);
        bfm.read(LOAD_A_COUNT, v);  checks++;
        if (v != ra) begin errors++; $display("    LOAD_A_COUNT %0d, expected %0d", v, ra); end
        bfm.read(LOAD_B_COUNT, v);  checks++;
        if (v != rb) begin errors++; $display("    LOAD_B_COUNT %0d, expected %0d", v, rb); end
    endtask

    task automatic start_mmul(input int M, input int NN, input int K, input bit ta, input bit q,
                              input int ab, input int bb, input int cb);
        bfm.write(DIM_M, M);  bfm.write(DIM_N, NN);  bfm.write(DIM_K, K);
        bfm.write(A_BASE, ab);  bfm.write(B_BASE, bb);  bfm.write(C_BASE, cb);
        bfm.write(OPTIONS, {30'd0, ta, q});
        bfm.write(IRQ_STAT, 1);
        bfm.write(IRQ_EN, 1);
        bfm.write(CTRL, 1);
    endtask

    task automatic wait_done(output int cyc, output logic [31:0] st);
        int t = 0;
        while (!irq && t < 200000) begin @(negedge clk); t++; end
        bfm.read(STATUS, st);
        bfm.read(CYCLES, v);
        cyc = v;
        bfm.write(IRQ_STAT, 1);
    endtask

    task automatic start_unload(input int cb, input int rows);
        dma_s2mm.clear();
        bfm.write(UNLOAD_ADDR, cb);
        bfm.write(UNLOAD_ROWS, rows);
    endtask

    task automatic check_c(input int rows_c, input int NN, input bit second, inout int bad);
        int t = 0;
        while (dma_s2mm.count < rows_c && t < 100000) begin @(negedge clk); t++; end
        repeat (2) @(negedge clk);
        checks++;
        if (dma_s2mm.count != rows_c) begin errors++; bad++; $display("    got %0d C rows, expected %0d", dma_s2mm.count, rows_c); end
        for (int r = 0; r < dma_s2mm.count && r < rows_c; r++) begin
            checks++;
            if (dma_s2mm.last[r] !== (r == rows_c - 1)) begin errors++; bad++; end
            for (int l = 0; l < N; l++) begin
                logic signed [DW-1:0] e = second ? CX2[r*N + l] : CX[r*N + l];
                checks++;
                if ($signed(dma_s2mm.data[r][l*DW +: DW]) !== e) begin
                    errors++;  bad++;
                    if (bad <= 4) $display("    C[%0d][%0d] got %0d exp %0d", (r*N+l)/NN, (r*N+l)%NN,
                                           $signed(dma_s2mm.data[r][l*DW +: DW]), e);
                end
            end
        end
    endtask

    task automatic run_case(input string name, input int M, input int NN, input int K,
                            input bit ta, input bit q, input int ab, input int bb, input int cb,
                            input int amp);
        int bad = 0, cyc;
        bit any_sat;
        logic [31:0] st;
        real util;
        make_job(M, NN, K, ta, q, amp, 0, any_sat);
        dma_load_ab(ab, M*K, bb, K*NN);
        start_mmul(M, NN, K, ta, q, ab, bb, cb);
        wait_done(cyc, st);
        checks++;
        if (st[1] !== 1'b1 || st[3] !== 1'b0) begin errors++; bad++; $display("    no clean DONE: STATUS=0x%h", st); end
        checks++;
        if (st[2] !== any_sat) begin errors++; bad++; $display("    SAT flag %b, expected %b", st[2], any_sat); end
        start_unload(cb, M*NN/N);
        check_c(M*NN/N, NN, 0, bad);
        util = 100.0 * (M*NN*K) / (64.0 * cyc);
        if (bad == 0) $display("  PASS  %-36s %0dx%0dx%0d %5d cycles  PE use %5.1f%%", name, M, NN, K, cyc, util);
        else          $display("  FAIL  %s (%0d errors)", name, bad);
    endtask

    // ping/pong: job 2 loads into the upper BRAM half while job 1 computes,
    // and C of job 1 streams out while job 2 computes
    task automatic run_pingpong();
        int bad = 0, cyc1, cyc2, t0, t1;
        bit s1, s2;
        logic [31:0] st;
        localparam int M = 32, NN = 32, K = 32;
        // job 1 -> lower half
        make_job(M, NN, K, 0, 1, 4000, 0, s1);
        dma_load_ab(0, M*K, 0, K*NN);
        t0 = $time;
        start_mmul(M, NN, K, 0, 1, 0, 0, 0);
        // job 2 data into the upper half WHILE job 1 runs
        make_job(M, NN, K, 0, 1, 4000, 1, s2);
        dma_load_ab(256, M*K, 256, K*NN);
        wait_done(cyc1, st);
        checks++;
        if (st[3] !== 1'b0) begin errors++; bad++; end
        start_mmul(M, NN, K, 0, 1, 256, 256, 256);
        // C of job 1 streams out WHILE job 2 runs
        start_unload(0, M*NN/N);
        check_c(M*NN/N, NN, 0, bad);
        wait_done(cyc2, st);
        t1 = $time;
        start_unload(256, M*NN/N);
        check_c(M*NN/N, NN, 1, bad);
        if (bad == 0) $display("  PASS  %-36s 2 x %0dx%0dx%0d, %0d + %0d cycles, %0d ns start-to-done",
                               "ping/pong: load + unload overlap", M, NN, K, cyc1, cyc2, t1 - t0);
        else          $display("  FAIL  ping/pong (%0d errors)", bad);
    endtask

    initial begin
        $display("=== tb_mm_accel_system v2 : 2 DMAs -> BRAM -> transpose -> outer-product PEs -> BRAM -> DMA ===");
        repeat (5) @(negedge clk);
        aresetn = 1;
        repeat (5) @(negedge clk);
        dma_a.gap_pct = 20;
        dma_b.gap_pct = 30;
        dma_b.seed    = 77;
        dma_s2mm.ready_pct = 70;

        bfm.read(INFO, v);
        checks++;
        if (v !== 32'h4D08_0200) begin errors++; $display("  FAIL  INFO = 0x%h", v); end
        else $display("  PASS  INFO register 0x%h", v);
        bfm.read(HWCFG, v);
        checks++;
        if (v !== 32'h007D_0208) begin errors++; $display("  FAIL  HWCFG = 0x%h", v); end
        else $display("  PASS  HWCFG register 0x%h (125 MHz, feature level 8)", v);

        //        name                                M   N   K  TA Q15  A    B    C   amp
        run_case("8x8x8  Q15",                         8,  8,  8, 0, 1,   0,   0,   0, 8000);
        run_case("16x16x16  Q15",                     16, 16, 16, 0, 1,   0,   0,   0, 6000);
        run_case("non-square 24x16, K=32",            24, 16, 32, 0, 1,   0,   0,   0, 4000);
        run_case("non-square 16x24, K=8",             16, 24,  8, 0, 1,   0,   0,   0, 6000);
        run_case("TA flag: A stored as A^T",          16, 24,  8, 1, 1,   0,   0,   0, 6000);
        run_case("TA flag, K=40",                     24,  8, 40, 1, 1,   0,   0,   0, 4000);
        run_case("BRAM pong half (bases 256/256/300)",16, 16, 16, 0, 1, 256, 256, 300, 6000);
        run_case("raw integer mode, saturates",        8,  8,  8, 0, 0,   0,   0,   0,  200);
        run_case("64x64x64 (full BRAM)",              64, 64, 64, 0, 1,   0,   0,   0, 3000);
        run_pingpong();

        // ---------------- refused configuration
        bfm.write(IRQ_STAT, 1);
        bfm.write(DIM_M, 12);
        bfm.write(CTRL, 1);
        repeat (3) @(negedge clk);
        bfm.read(STATUS, v);
        checks++;
        if (v[3] !== 1'b1 || !irq) begin errors++; $display("  FAIL  bad DIM_M not refused (STATUS 0x%h)", v); end
        else $display("  PASS  DIM_M = 12 refused with ERR + IRQ");

        if (errors == 0) $display("RESULT: PASS  (%0d checks)", checks);
        else             $display("RESULT: FAIL  (%0d errors / %0d checks)", errors, checks);
        $finish;
    end

    initial begin
        #50ms;
        $display("RESULT: FAIL  (global timeout)");
        $finish;
    end
endmodule
