`timescale 1ns/1ps
// ============================================================================
// tb_mm_accel_system - whole PL datapath, driven exactly like the software
//
//   bfm       (AXI-Lite) = Zynq PS writing/reading registers
//   dma_mm2s  (stream)   = AXI DMA reading A and B from DDR
//   dma_s2mm  (stream)   = AXI DMA writing C back to DDR
//
// Every case:  stream A -> BRAM A, stream B -> BRAM B, set DIM/BASE/OPTIONS,
// START, wait for IRQ, stream C out, compare with a bit-exact golden model.
// ============================================================================
module tb_mm_accel_system;
    localparam int N = 8, DW = 16, DEPTH = 512, RW = 128, MAXE = 64*64;
    localparam logic [11:0] CTRL = 12'h00, STATUS = 12'h04, IRQ_EN = 12'h08, IRQ_STAT = 12'h0C,
                            DIM_M = 12'h10, DIM_N = 12'h14, DIM_K = 12'h18, A_BASE = 12'h1C,
                            B_BASE = 12'h20, C_BASE = 12'h24, OPTIONS = 12'h28, LOAD_DEST = 12'h2C,
                            LOAD_ADDR = 12'h30, LOAD_COUNT = 12'h34, UNLOAD_ADDR = 12'h38,
                            UNLOAD_ROWS = 12'h3C, CYCLES = 12'h40, INFO = 12'h44;

    logic clk = 1'b0, aresetn = 1'b0;
    always #5 clk = ~clk;                                   // 100 MHz like FCLK_CLK0

    wire [11:0] awaddr, araddr;  wire [2:0] awprot, arprot;  wire [31:0] wdata, rdata;
    wire [3:0]  wstrb;  wire [1:0] bresp, rresp;
    wire awvalid, awready, wvalid, wready, bvalid, bready, arvalid, arready, rvalid, rready;
    wire [RW-1:0] s_tdata, m_tdata;  wire [RW/8-1:0] s_tkeep, m_tkeep;
    wire s_tlast, s_tvalid, s_tready, m_tlast, m_tvalid, m_tready, irq;

    axil_master_bfm #(.AW(12)) bfm (
        .aclk(clk), .awaddr(awaddr), .awprot(awprot), .awvalid(awvalid), .awready(awready),
        .wdata(wdata), .wstrb(wstrb), .wvalid(wvalid), .wready(wready), .bresp(bresp),
        .bvalid(bvalid), .bready(bready), .araddr(araddr), .arprot(arprot), .arvalid(arvalid),
        .arready(arready), .rdata(rdata), .rresp(rresp), .rvalid(rvalid), .rready(rready));
    axis_master_bfm #(.W(RW)) dma_mm2s (.aclk(clk), .tdata(s_tdata), .tkeep(s_tkeep),
        .tlast(s_tlast), .tvalid(s_tvalid), .tready(s_tready));
    axis_slave_bfm #(.W(RW), .MAX(1024)) dma_s2mm (.aclk(clk), .tdata(m_tdata), .tkeep(m_tkeep),
        .tlast(m_tlast), .tvalid(m_tvalid), .tready(m_tready));

    mm_accel_sim_top #(.N(N), .DEPTH(DEPTH)) dut (
        .aclk(clk), .aresetn(aresetn),
        .s_axi_awaddr(awaddr), .s_axi_awprot(awprot), .s_axi_awvalid(awvalid), .s_axi_awready(awready),
        .s_axi_wdata(wdata), .s_axi_wstrb(wstrb), .s_axi_wvalid(wvalid), .s_axi_wready(wready),
        .s_axi_bresp(bresp), .s_axi_bvalid(bvalid), .s_axi_bready(bready),
        .s_axi_araddr(araddr), .s_axi_arprot(arprot), .s_axi_arvalid(arvalid), .s_axi_arready(arready),
        .s_axi_rdata(rdata), .s_axi_rresp(rresp), .s_axi_rvalid(rvalid), .s_axi_rready(rready),
        .s_axis_tdata(s_tdata), .s_axis_tkeep(s_tkeep), .s_axis_tlast(s_tlast),
        .s_axis_tvalid(s_tvalid), .s_axis_tready(s_tready),
        .m_axis_tdata(m_tdata), .m_axis_tkeep(m_tkeep), .m_axis_tlast(m_tlast),
        .m_axis_tvalid(m_tvalid), .m_axis_tready(m_tready), .irq(irq));

    // "DDR" images, row-major int16
    logic signed [DW-1:0] A   [0:MAXE-1];     // A (MxK) as the maths sees it
    logic signed [DW-1:0] DDR [0:MAXE-1];     // what is streamed (A, A^T or B)
    logic signed [DW-1:0] B   [0:MAXE-1];
    logic signed [DW-1:0] CX  [0:MAXE-1];     // expected C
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

    // stream nelem values of DDR[] (8 per beat) into BRAM dest at row base
    task automatic dma_load(input bit dest, input int base, input int nelem);
        logic [RW-1:0] w;
        int rows = nelem / N;
        bfm.write(LOAD_DEST, dest);
        bfm.write(LOAD_ADDR, base);
        for (int r = 0; r < rows; r++) begin
            for (int l = 0; l < N; l++) w[l*DW +: DW] = DDR[r*N + l];
            dma_mm2s.send(w, r == rows - 1);
        end
        repeat (3) @(negedge clk);
        bfm.read(LOAD_COUNT, v);
        checks++;
        if (v != rows) begin errors++; $display("    LOAD_COUNT %0d, expected %0d", v, rows); end
    endtask

    task automatic run_case(input string name, input int M, input int NN, input int K,
                            input bit ta, input bit q, input int ab, input int bb, input int cb,
                            input int amp);
        int rows_c = M*NN/N, t, bad = 0, cyc;
        bit any_sat = 0;
        longint acc;
        real util;
        // ---------------- data + golden model
        for (int i = 0; i < M*K;  i++) A[i] = rnd(-amp, amp);
        for (int i = 0; i < K*NN; i++) B[i] = rnd(-amp, amp);
        for (int i = 0; i < M; i++)
            for (int j = 0; j < NN; j++) begin
                acc = 0;
                for (int k = 0; k < K; k++) acc += longint'(A[i*K + k]) * B[k*NN + j];
                CX[i*NN + j] = wbq(acc, q, any_sat);
            end
        // ---------------- DMA in: A (or A^T) then B
        for (int i = 0; i < M; i++)
            for (int k = 0; k < K; k++)
                if (ta) DDR[k*M + i] = A[i*K + k];
                else    DDR[i*K + k] = A[i*K + k];
        dma_load(0, ab, M*K);
        for (int i = 0; i < K*NN; i++) DDR[i] = B[i];
        dma_load(1, bb, K*NN);
        // ---------------- configure + start
        bfm.write(DIM_M, M);  bfm.write(DIM_N, NN);  bfm.write(DIM_K, K);
        bfm.write(A_BASE, ab);  bfm.write(B_BASE, bb);  bfm.write(C_BASE, cb);
        bfm.write(OPTIONS, {30'd0, ta, q});
        bfm.write(IRQ_STAT, 1);
        bfm.write(IRQ_EN, 1);
        bfm.write(CTRL, 1);
        t = 0;
        while (!irq && t < 200000) begin @(negedge clk); t++; end
        bfm.read(STATUS, v);
        checks++;
        if (!irq || v[1] !== 1'b1 || v[3] !== 1'b0) begin
            errors++;  bad++;  $display("    no clean DONE: irq=%b STATUS=0x%h", irq, v);
        end
        checks++;
        if (v[2] !== any_sat) begin errors++; bad++; $display("    SAT flag %b, expected %b", v[2], any_sat); end
        bfm.read(CYCLES, v);
        cyc = v;
        bfm.write(IRQ_STAT, 1);
        // ---------------- DMA out: C
        dma_s2mm.clear();
        bfm.write(UNLOAD_ADDR, cb);
        bfm.write(UNLOAD_ROWS, rows_c);
        t = 0;
        while (dma_s2mm.count < rows_c && t < 100000) begin @(negedge clk); t++; end
        repeat (2) @(negedge clk);
        checks++;
        if (dma_s2mm.count != rows_c) begin errors++; bad++; $display("    got %0d C rows, expected %0d", dma_s2mm.count, rows_c); end
        for (int r = 0; r < dma_s2mm.count && r < rows_c; r++) begin
            checks++;
            if (dma_s2mm.last[r] !== (r == rows_c - 1)) begin errors++; bad++; end
            for (int l = 0; l < N; l++) begin
                checks++;
                if ($signed(dma_s2mm.data[r][l*DW +: DW]) !== CX[r*N + l]) begin
                    errors++;  bad++;
                    if (bad <= 4) $display("    C[%0d][%0d] got %0d exp %0d", (r*N+l)/NN, (r*N+l)%NN,
                                           $signed(dma_s2mm.data[r][l*DW +: DW]), CX[r*N + l]);
                end
            end
        end
        util = 100.0 * (M*NN*K) / (64.0 * cyc);
        if (bad == 0) $display("  PASS  %s %0dx%0dx%0d %0d cycles  PE use %5.1f%%", name, M, NN, K, cyc, util);
        else          $display("  FAIL  %s (%0d errors)", name, bad);
    endtask

    initial begin
        $display("=== tb_mm_accel_system : DMA in -> BRAM -> LUTRAM -> 8x8 PEs -> BRAM -> DMA out ===");
        repeat (5) @(negedge clk);
        aresetn = 1;
        repeat (5) @(negedge clk);
        dma_mm2s.gap_pct = 20;
        dma_s2mm.ready_pct = 70;

        bfm.read(INFO, v);
        checks++;
        if (v !== 32'h4D08_0200) begin errors++; $display("  FAIL  INFO = 0x%h", v); end
        else $display("  PASS  INFO register 0x%h", v);

        //        name                                M   N   K  TA Q15  A    B    C   amp
        run_case("8x8x8  Q15",                         8,  8,  8, 0, 1,   0,   0,   0, 8000);
        run_case("16x16x16  Q15",                     16, 16, 16, 0, 1,   0,   0,   0, 6000);
        run_case("non-square 24x16, K=32",            24, 16, 32, 0, 1,   0,   0,   0, 4000);
        run_case("non-square 16x24, K=8",             16, 24,  8, 0, 1,   0,   0,   0, 6000);
        run_case("TA flag: A stored as A^T",          16, 24,  8, 1, 1,   0,   0,   0, 6000);
        run_case("BRAM pong half (bases 256/256/300)",16, 16, 16, 0, 1, 256, 256, 300, 6000);
        run_case("raw integer mode, saturates",        8,  8,  8, 0, 0,   0,   0,   0,  200);
        run_case("64x64x64 (full BRAM)",              64, 64, 64, 0, 1,   0,   0,   0, 3000);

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
