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

    // program side (v2.2): prog_ctrl is modelled by the testbench
    logic prog_running = 0, prog_done = 0, prog_fault = 0, prog_sat = 0, prog_irq = 0;
    logic [7:0] prog_pc = 8'h2A, exc_pc = 8'h05;
    logic [3:0] exc_cause = 4'd3;
    wire  prog_run, prog_abort, imem_we;
    wire  [7:0]  prog_entry;
    // v2.7: events / signals / loops (prog_ctrl side modelled here)
    wire  [7:0]  ev_inc, ev_clr, sig_clr;
    logic [31:0] ev_count = 32'h7654_3210;
    logic [7:0]  sig_flags = 8'hA5;
    logic [15:0] sig_count = 16'd300;
    logic        prog_waiting = 0;
    logic [2:0]  loop_depth = 0;
    wire  [7:0]  imem_waddr, imem_raddr;
    wire  [31:0] imem_wdata;
    wire  [31:0] imem_rdata = {24'hABCDEF, imem_raddr};   // read-back = marker + address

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
        .unload_busy(unload_busy),
        .prog_run(prog_run), .prog_abort(prog_abort), .prog_entry(prog_entry),
        .ev_inc(ev_inc), .ev_clr(ev_clr), .sig_clr(sig_clr), .ev_count(ev_count),
        .sig_flags(sig_flags), .sig_count(sig_count), .prog_waiting(prog_waiting),
        .loop_depth(loop_depth),
        .imem_we(imem_we), .imem_waddr(imem_waddr), .imem_wdata(imem_wdata),
        .imem_raddr(imem_raddr), .imem_rdata(imem_rdata),
        .prog_running(prog_running), .prog_done(prog_done), .prog_fault(prog_fault),
        .prog_sat(prog_sat), .prog_pc(prog_pc), .exc_pc(exc_pc), .exc_cause(exc_cause),
        .prog_irq(prog_irq), .irq(irq));

    // pulse counters
    int n_start = 0, n_arm = 0, n_armb = 0, n_go = 0, n_run = 0, n_abort = 0, n_imem = 0;
    logic [7:0]  last_wa;
    logic [31:0] last_wd;
    logic [7:0]  last_inc = 0, last_clr = 0, last_sclr = 0;
    int n_inc = 0, n_clr = 0, n_sclr = 0;
    always @(posedge clk) begin
        if (start)     n_start <= n_start + 1;
        if (load_a_arm) n_arm  <= n_arm + 1;
        if (load_b_arm) n_armb <= n_armb + 1;
        if (unload_go) n_go    <= n_go + 1;
        if (prog_run)   n_run   <= n_run + 1;
        if (prog_abort) n_abort <= n_abort + 1;
        if (imem_we) begin n_imem <= n_imem + 1;  last_wa <= imem_waddr;  last_wd <= imem_wdata; end
        if (ev_inc  != 0) begin n_inc  <= n_inc + 1;   last_inc  <= ev_inc;  end
        if (ev_clr  != 0) begin n_clr  <= n_clr + 1;   last_clr  <= ev_clr;  end
        if (sig_clr != 0) begin n_sclr <= n_sclr + 1;  last_sclr <= sig_clr; end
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
        rd_chk("HWCFG (125 MHz, feature level 8)", HWCFG, 32'h007D_0208);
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

        // ---- v2.2 program mode: instruction memory window and program registers
        rd_chk("IMEM_DEPTH", 12'h064, 64);
        bfm.write(12'h414, 32'hA012_3456);                   // IMEM[5]
        repeat (2) @(negedge clk);
        chk("IMEM write -> 1 imem_we pulse", n_imem, 1);
        chk("imem_waddr", last_wa, 5);
        chk("imem_wdata", last_wd, 32'hA012_3456);
        rd_chk("IMEM[5] read-back path", 12'h414, 32'hABCD_EF05);
        rd_chk("IMEM beyond IDEPTH reads 0", 12'h500, 0);
        bfm.write(12'h500, 32'h1);                           // IMEM[64]: out of range
        repeat (2) @(negedge clk);
        chk("IMEM write beyond IDEPTH ignored", n_imem, 1);
        prog_running = 1;
        bfm.write(12'h400, 32'h1000_0000);
        repeat (2) @(negedge clk);
        chk("IMEM write ignored while running", n_imem, 1);
        prog_running = 0;
        bfm.write(12'h110, 32'd200);                         // no alias onto DIM_M (0x10)
        rd_chk("0x110 does not alias DIM_M", DIM_M, 64);

        bfm.write(12'h050, 1);                               // PROG_CTRL.RUN
        repeat (2) @(negedge clk);
        chk("RUN -> 1 prog_run pulse", n_run, 1);
        rd_chk("RUN clears CYCLES", CYCLES, 0);
        busy = 1;
        bfm.write(12'h050, 1);
        repeat (2) @(negedge clk);
        chk("RUN ignored while busy", n_run, 1);
        busy = 0;
        bfm.write(12'h050, 2);                               // PROG_CTRL.ABORT
        repeat (2) @(negedge clk);
        chk("ABORT -> 1 prog_abort pulse", n_abort, 1);
        chk("ABORT does not start", n_run, 1);

        prog_done = 1;  prog_sat = 1;
        rd_chk("PROG_STATUS (DONE, SAT)", 12'h054, 32'hA);
        rd_chk("PROG_PC",   12'h058, 32'h2A);
        rd_chk("EXC_CAUSE", 12'h05C, 3);
        rd_chk("EXC_PC",    12'h060, 5);
        bfm.write(IRQ_STAT, 1);
        @(negedge clk);
        chk("irq low before prog_irq", irq, 0);
        prog_irq = 1;  @(negedge clk);  prog_irq = 0;
        @(negedge clk);
        chk("prog_irq raises the interrupt", irq, 1);
        bfm.write(IRQ_STAT, 1);

        // ---- v2.4 PROG_ENTRY
        rd_chk("PROG_ENTRY reset value", 12'h068, 0);
        bfm.write(12'h068, 32'h0000_0115);                   // only bits 7:0 are kept
        rd_chk("PROG_ENTRY read-back", 12'h068, 32'h15);
        chk("prog_entry port", prog_entry, 8'h15);

        // ---- v2.7 EVENT, SIG_FLAGS, SIG_COUNT, PROG_STATUS extensions
        rd_chk("EVENT counters", 12'h06C, 32'h7654_3210);
        bfm.write(12'h06C, 32'h0000_4021);                   // add to events 0 and 5, clear event 6
        repeat (2) @(negedge clk);
        chk("EVENT write -> 1 ev_inc pulse", n_inc, 1);
        chk("ev_inc bits", last_inc, 8'h21);
        chk("EVENT write -> 1 ev_clr pulse", n_clr, 1);
        chk("ev_clr bits", last_clr, 8'h40);
        rd_chk("SIG_FLAGS", 12'h070, 32'hA5);
        bfm.write(12'h070, 32'h0000_0005);                   // W1C bits 0 and 2
        repeat (2) @(negedge clk);
        chk("SIG_FLAGS W1C -> 1 sig_clr pulse", n_sclr, 1);
        chk("sig_clr bits", last_sclr, 8'h05);
        rd_chk("SIG_COUNT", 12'h074, 300);
        prog_waiting = 1;  loop_depth = 3'd2;  prog_done = 0;  prog_sat = 0;  prog_running = 1;
        rd_chk("PROG_STATUS (RUNNING, WAITING, depth 2)", 12'h054, 32'h51);
        prog_waiting = 0;  loop_depth = 3'd0;  prog_running = 0;

        if (errors == 0) $display("RESULT: PASS  (%0d checks)", checks);
        else             $display("RESULT: FAIL  (%0d errors / %0d checks)", errors, checks);
        $finish;
    end
endmodule
