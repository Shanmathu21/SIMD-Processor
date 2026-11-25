`timescale 1ns/1ps
// ============================================================================
// tb_mm_axil_regs - unit test of the AXI-Lite register block
//   INFO / reset values, read-back of every RW register, output ports,
//   LOAD_A/B_ADDR -> load_a/b_arm pulses, UNLOAD_ROWS -> unload_go pulse,
//   START -> one start pulse, DONE + IRQ + W1C clear, CYCLES,
//   START ignored while busy, invalid configurations -> ERR + IRQ.
// ============================================================================
module tb_mm_axil_regs;
    localparam int N = 8, DEPTH = 512, AB = 9;
    localparam logic [11:0] CTRL = 12'h00, STATUS = 12'h04, IRQ_EN = 12'h08, IRQ_STAT = 12'h0C,
                            DIM_M = 12'h10, DIM_N = 12'h14, DIM_K = 12'h18, A_BASE = 12'h1C,
                            B_BASE = 12'h20, C_BASE = 12'h24, OPTIONS = 12'h28, LOAD_B_ADDR = 12'h2C,
                            LOAD_A_ADDR = 12'h30, LOAD_A_COUNT = 12'h34, UNLOAD_ADDR = 12'h38,
                            UNLOAD_ROWS = 12'h3C, CYCLES = 12'h40, INFO = 12'h44,
                            LOAD_B_COUNT = 12'h48, HWCFG = 12'h4C;

    logic clk = 1'b0, aresetn = 1'b0;
    always #5 clk = ~clk;

    // AXI-Lite wires
    wire [11:0] awaddr, araddr;  wire [2:0] awprot, arprot;  wire [31:0] wdata, rdata;
    wire [3:0]  wstrb;  wire [1:0] bresp, rresp;
    wire awvalid, awready, wvalid, wready, bvalid, bready, arvalid, arready, rvalid, rready;

    // datapath side
    logic busy = 0, done = 0, sat = 0, unload_busy = 0;
    logic [15:0] rows_a = 16'd37, rows_b = 16'd19;
    wire  start, ta, qshift, load_a_arm, load_b_arm, unload_go, irq;
    wire  [7:0] dim_m, dim_n, dim_k;
    wire  [AB-1:0] a_base, b_base, c_base, load_a_addr, load_b_addr, unload_addr;
    wire  [15:0] unload_rows;

    axil_master_bfm #(.AW(12)) bfm (
        .aclk(clk), .awaddr(awaddr), .awprot(awprot), .awvalid(awvalid), .awready(awready),
        .wdata(wdata), .wstrb(wstrb), .wvalid(wvalid), .wready(wready), .bresp(bresp),
        .bvalid(bvalid), .bready(bready), .araddr(araddr), .arprot(arprot), .arvalid(arvalid),
        .arready(arready), .rdata(rdata), .rresp(rresp), .rvalid(rvalid), .rready(rready));

    mm_axil_regs #(.N(N), .DEPTH(DEPTH), .CLK_MHZ(125)) dut (
        .aclk(clk), .aresetn(aresetn),
        .s_axi_awaddr(awaddr), .s_axi_awprot(awprot), .s_axi_awvalid(awvalid), .s_axi_awready(awready),
        .s_axi_wdata(wdata), .s_axi_wstrb(wstrb), .s_axi_wvalid(wvalid), .s_axi_wready(wready),
        .s_axi_bresp(bresp), .s_axi_bvalid(bvalid), .s_axi_bready(bready),
        .s_axi_araddr(araddr), .s_axi_arprot(arprot), .s_axi_arvalid(arvalid), .s_axi_arready(arready),
        .s_axi_rdata(rdata), .s_axi_rresp(rresp), .s_axi_rvalid(rvalid), .s_axi_rready(rready),
        .start(start), .dim_m(dim_m), .dim_n(dim_n), .dim_k(dim_k),
        .a_base(a_base), .b_base(b_base), .c_base(c_base), .ta(ta), .qshift(qshift),
        .busy(busy), .done(done), .sat(sat),
        .load_a_arm(load_a_arm), .load_a_addr(load_a_addr), .rows_a(rows_a),
        .load_b_arm(load_b_arm), .load_b_addr(load_b_addr), .rows_b(rows_b),
        .unload_go(unload_go), .unload_addr(unload_addr), .unload_rows(unload_rows),
        .unload_busy(unload_busy), .irq(irq));

    // pulse counters
    int n_start = 0, n_arm = 0, n_armb = 0, n_go = 0;
    always @(posedge clk) begin
        if (start)     n_start <= n_start + 1;
        if (load_a_arm) n_arm  <= n_arm + 1;
        if (load_b_arm) n_armb <= n_armb + 1;
        if (unload_go) n_go    <= n_go + 1;
    end

    int errors = 0, checks = 0;
    logic [31:0] v;

    task automatic chk(input string name, input logic [31:0] got, input logic [31:0] exp);
        checks++;
        if (got !== exp) begin
            errors++;  $display("  FAIL  %s got 0x%h exp 0x%h", name, got, exp);
        end else       $display("  PASS  %s 0x%h", name, got);
    endtask

    task automatic rd_chk(input string name, input logic [11:0] a, input logic [31:0] exp);
        bfm.read(a, v);
        chk(name, v, exp);
    endtask

    task automatic set_cfg(input int m, input int n, input int k, input int ab, input int bb, input int cb);
        bfm.write(DIM_M, m);  bfm.write(DIM_N, n);  bfm.write(DIM_K, k);
        bfm.write(A_BASE, ab);  bfm.write(B_BASE, bb);  bfm.write(C_BASE, cb);
    endtask

    task automatic bad_start(input string name);
        int s0 = n_start;
        bfm.write(IRQ_STAT, 1);
        bfm.write(CTRL, 1);
        repeat (2) @(negedge clk);
        bfm.read(STATUS, v);
        checks++;
        if (n_start != s0 || v[3] !== 1'b1) begin
            errors++;  $display("  FAIL  %s (start pulses %0d, STATUS 0x%h)", name, n_start - s0, v);
        end else $display("  PASS  %s refused, ERR set", name);
    endtask

    initial begin
        $display("=== tb_mm_axil_regs : AXI-Lite control / status ===");
        repeat (4) @(negedge clk);
        aresetn = 1;

        rd_chk("INFO",                    INFO,    32'h4D08_0200);
        rd_chk("HWCFG (125 MHz, version 2)", HWCFG, 32'h007D_0200);
        rd_chk("reset DIM_M",             DIM_M,   32'd8);
        rd_chk("reset OPTIONS (Q15 on)",  OPTIONS, 32'd1);

        // ---- read-back and output ports
        set_cfg(16, 24, 32, 10, 20, 30);
        bfm.write(OPTIONS, 3);  bfm.write(UNLOAD_ADDR, 7);
        rd_chk("DIM_M",  DIM_M,  16);   rd_chk("DIM_N",  DIM_N,  24);   rd_chk("DIM_K",  DIM_K, 32);
        rd_chk("A_BASE", A_BASE, 10);   rd_chk("B_BASE", B_BASE, 20);   rd_chk("C_BASE", C_BASE, 30);
        rd_chk("OPTIONS", OPTIONS, 3);
        rd_chk("UNLOAD_ADDR", UNLOAD_ADDR, 7);
        chk("ports dim_m/n/k", {8'd0, dim_m, dim_n, dim_k}, {8'd0, 8'd16, 8'd24, 8'd32});
        chk("ports a/b/c_base", {a_base, b_base, c_base}, {9'd10, 9'd20, 9'd30});
        chk("ports ta, qshift", {ta, qshift}, 2'b11);
        rd_chk("LOAD_A_COUNT mirrors rows_a", LOAD_A_COUNT, 37);
        rd_chk("LOAD_B_COUNT mirrors rows_b", LOAD_B_COUNT, 19);

        // ---- loader / unloader pulses
        bfm.write(LOAD_A_ADDR, 123);
        repeat (2) @(negedge clk);
        chk("LOAD_A_ADDR -> 1 load_a_arm pulse", n_arm, 1);
        chk("load_a_addr port", load_a_addr, 123);
        chk("no load_b_arm pulse", n_armb, 0);
        bfm.write(LOAD_B_ADDR, 300);
        repeat (2) @(negedge clk);
        chk("LOAD_B_ADDR -> 1 load_b_arm pulse", n_armb, 1);
        chk("load_b_addr port", load_b_addr, 300);
        rd_chk("LOAD_B_ADDR read-back", LOAD_B_ADDR, 300);
        chk("load_a_arm still 1 pulse", n_arm, 1);
        bfm.write(UNLOAD_ROWS, 64);
        repeat (2) @(negedge clk);
        chk("UNLOAD_ROWS -> 1 unload_go pulse", n_go, 1);
        chk("unload_rows port", unload_rows, 64);
        unload_busy = 1;
        bfm.write(UNLOAD_ROWS, 5);
        repeat (2) @(negedge clk);
        chk("UNLOAD_ROWS ignored while unloading", n_go, 1);
        bfm.read(STATUS, v);
        chk("STATUS.UNLOAD_BUSY", v[4], 1);
        unload_busy = 0;

        // ---- valid start, busy, done, IRQ
        set_cfg(16, 16, 16, 0, 0, 0);
        bfm.write(CTRL, 1);
        repeat (2) @(negedge clk);
        chk("START -> 1 start pulse", n_start, 1);
        repeat (2) @(negedge clk);
        busy = 1;
        repeat (40) @(negedge clk);
        bfm.write(CTRL, 1);                                  // must be ignored while busy
        chk("START ignored while busy", n_start, 1);
        busy = 0;  done = 1;  sat = 1;
        @(negedge clk);  done = 0;
        bfm.read(STATUS, v);
        chk("STATUS after done (DONE,SAT)", v[3:0], 4'b0110);
        chk("irq low while IRQ_EN = 0", irq, 0);
        rd_chk("IRQ_STAT pending", IRQ_STAT, 1);
        bfm.write(IRQ_EN, 1);
        @(negedge clk);
        chk("irq high after IRQ_EN = 1", irq, 1);
        bfm.write(IRQ_STAT, 1);
        @(negedge clk);
        chk("irq cleared by W1C", irq, 0);
        bfm.read(CYCLES, v);
        checks++;
        if (v < 40 || v > 48) begin errors++; $display("  FAIL  CYCLES = %0d (busy was ~44)", v); end
        else $display("  PASS  CYCLES = %0d", v);
        sat = 0;

        // ---- invalid configurations
        set_cfg(12, 16, 16, 0, 0, 0);    bad_start("DIM_M = 12 (not multiple of 8)");
        set_cfg(16, 16, 0, 0, 0, 0);     bad_start("DIM_K = 0");
        set_cfg(256, 8, 8, 0, 0, 0);     bad_start("DIM_M = 256 (> 255)");
        set_cfg(16, 16, 16, 500, 0, 0);  bad_start("A does not fit (A_BASE 500)");
        set_cfg(64, 64, 64, 0, 0, 1);    bad_start("C does not fit (C_BASE 1, 512 rows)");
        chk("irq raised for refused START", irq, 1);

        // ---- largest valid size still starts
        set_cfg(64, 64, 64, 0, 0, 0);
        bfm.write(CTRL, 1);
        repeat (2) @(negedge clk);
        chk("64x64x64 accepted", n_start, 2);

        if (errors == 0) $display("RESULT: PASS  (%0d checks)", checks);
        else             $display("RESULT: FAIL  (%0d errors / %0d checks)", errors, checks);
        $finish;
    end
endmodule
