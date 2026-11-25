`timescale 1ns/1ps
// ============================================================================
// tb_mm_prog_system (v2.2 / v2.4) - program mode through the whole PL datapath
//
// Same set-up as tb_mm_accel_system (BFMs for the PS and the DMAs), but the
// multiplies are run by a PROGRAM in the instruction memory:
//   1  one MMUL program, bit-exact result, one interrupt
//   2  three MMULs (different sizes, TA, integer + saturation) in ONE program,
//      one interrupt for all, PROG_STATUS.SAT = OR of the three
//   3  64x64x64 program: cycles = register mode + a few clocks
//   4  every exception: illegal opcode, TRAP, bad size, does not fit,
//      wrong operand memory, reserved flag, CFG flags, PC overflow, ABORT;
//      writes to IMEM and register START ignored while a program runs
//   5  register mode (v2) still works after programs
//  v2.4 (MOV in the vector_unit, PROG_ENTRY):
//   6  MMUL -> MOV C->B -> MMUL: the second multiply uses the first result
//      without leaving the PL (C2 = A * (A * B)), one interrupt
//   7  MOV in all six directions (A->B, B->A, A->C, C->B, B->C, C->A)
//   8  full-memory MOV (64 slots = 512 rows), clocks per row
//   9  MOV exceptions: same memory, scalar memory, flags, 0 slots,
//      destination / source past the end, more than 64 slots
//  10  two programs resident: RUN at PROG_ENTRY, entry beyond IMEM faults
// ============================================================================
module tb_mm_prog_system;
    localparam int N = 8, DW = 16, DEPTH = 512, RW = 128, MAXE = 64*64, NJ = 4;
    localparam logic [11:0] CTRL = 12'h00, STATUS = 12'h04, IRQ_EN = 12'h08, IRQ_STAT = 12'h0C,
                            DIM_M = 12'h10, DIM_N = 12'h14, DIM_K = 12'h18, A_BASE = 12'h1C,
                            B_BASE = 12'h20, C_BASE = 12'h24, OPTIONS = 12'h28, LOAD_B_ADDR = 12'h2C,
                            LOAD_A_ADDR = 12'h30, LOAD_A_COUNT = 12'h34, UNLOAD_ADDR = 12'h38,
                            UNLOAD_ROWS = 12'h3C, CYCLES = 12'h40, INFO = 12'h44,
                            LOAD_B_COUNT = 12'h48, HWCFG = 12'h4C,
                            PROG_CTRL = 12'h50, PROG_STATUS = 12'h54, PROG_PC = 12'h58,
                            EXC_CAUSE = 12'h5C, EXC_PC = 12'h60, IMEM_DEPTH = 12'h64,
                            PROG_ENTRY = 12'h68, IMEM = 12'h400;
    // instruction set (mm_prog_ctrl.v)
    localparam int OP_TRAP = 0, OP_END = 1, OP_CFG = 2, OP_MOV = 4, OP_SETS = 3, OP_VADD = 5, OP_VSUB = 6, OP_VMUL = 7, OP_VAXPY = 8, OP_VPERM = 9, OP_MMUL = 10;
    localparam int F_Q15 = 1, F_TA = 2, F_ACC = 4;
    localparam int MEM_A = 0, MEM_B = 1, MEM_C = 2, MEM_S = 3;
    // EXC_PC is the register offset above, so the PC-overflow cause is EXC_PC_OVF
    localparam int EXC_ILLEGAL = 1, EXC_OPERAND = 2, EXC_SIZE = 3, EXC_PC_OVF = 4, EXC_ABORT = 5;

    logic clk = 1'b0, aresetn = 1'b0;
    always #4 clk = ~clk;                                   // 125 MHz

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

    // "DDR" images and expected results (one slot per job)
    logic signed [DW-1:0] A  [0:MAXE-1];
    logic signed [DW-1:0] DA [0:MAXE-1];
    logic signed [DW-1:0] DB [0:MAXE-1];
    logic signed [DW-1:0] EXP[0:NJ-1][0:MAXE-1];
    int errors = 0, checks = 0, seed = 2027;
    logic [31:0] v;

    // interrupt edges = number of interrupts raised
    int n_irq = 0;
    always @(posedge irq) n_irq++;

    // start pulses seen by the sequencer (one per MMUL)
    int n_seq_start = 0;
    always @(posedge clk) if (dut.start) n_seq_start++;

    // ------------------------------------------------------------ helpers
    function automatic int rnd(input int lo, input int hi);
        return lo + (($random(seed) & 32'h7FFF_FFFF) % (hi - lo + 1));
    endfunction

    function automatic logic signed [DW-1:0] wbq(input longint x, input bit q, inout bit s);
        longint r = q ? ((x + 16384) >>> 15) : x;
        if (r > 32767)  begin s = 1; return 16'sh7FFF; end
        if (r < -32768) begin s = 1; return 16'sh8000; end
        return r[DW-1:0];
    endfunction

    function automatic logic [31:0] enc(input int op, input int fl, input int rd, input int rs1, input int rs2);
        enc = {op[3:0], fl[3:0], rd[7:0], rs1[7:0], rs2[7:0]};
    endfunction
    function automatic logic [31:0] i_end();
        i_end = enc(OP_END, 0, 0, 0, 0);
    endfunction
    function automatic logic [31:0] i_cfg(input int m, input int n, input int k);
        i_cfg = enc(OP_CFG, 0, m, n, k);
    endfunction
    function automatic int opnd(input int mem, input int row);
        opnd = (mem << 6) | ((row / N) & 6'h3F);
    endfunction
    // C[c_row] = A[a_row] * B[b_row], rows multiples of 8
    function automatic logic [31:0] i_mmul(input int fl, input int c_row, input int a_row, input int b_row);
        i_mmul = enc(OP_MMUL, fl, opnd(MEM_C, c_row), opnd(MEM_A, a_row), opnd(MEM_B, b_row));
    endfunction
    // dst_mem[dst_row ..] <- src_mem[src_row ..], 'rows' rows (multiples of 8)
    function automatic logic [31:0] i_mov(input int dst_mem, input int dst_row,
                                          input int src_mem, input int src_row, input int rows);
        i_mov = enc(OP_MOV, 0, opnd(dst_mem, dst_row), opnd(src_mem, src_row), rows / N);
    endfunction

    // v2.5 vector instructions: RD = destination, RS1 = x, RS2 = y
    function automatic logic [31:0] i_vec(input int op, input int fl, input int dm, input int dr,
                                          input int xm, input int xr, input int ym, input int yr);
        return enc(op, fl, opnd(dm, dr), opnd(xm, xr), opnd(ym, yr));
    endfunction
    function automatic logic [31:0] i_sets(input int sv);
        return enc(OP_SETS, 0, 0, (sv >> 8) & 255, sv & 255);
    endfunction
    // reference model of one lane (same maths as the hardware)
    function automatic logic signed [DW-1:0] vref(input int op, input bit q, input int sv,
                                                   input int x, input int y);
        longint r;
        case (op)
            1: r = longint'(x) + y;
            2: r = longint'(x) - y;
            3: r = q ? ((longint'(x) * y + 16384) >>> 15) : longint'(x) * y;
            default: r = q ? ((longint'(sv) * x + (longint'(y) <<< 15) + 16384) >>> 15)
                           : longint'(sv) * x + y;
        endcase
        if (r > 32767)  return 16'sh7FFF;
        if (r < -32768) return 16'sh8000;
        return r[DW-1:0];
    endfunction
    task automatic chk(input string name, input logic [31:0] got, input logic [31:0] exp);
        checks++;
        if (got !== exp) begin errors++; $display("  FAIL  %s: got 0x%h, expected 0x%h", name, got, exp); end
    endtask

    // random A (MxK), B (KxN), expected C into EXP[j]; DA = what DMA 0 streams (A or A^T)
    task automatic make_job(input int j, input int M, input int NN, input int K, input bit ta,
                            input bit q, input int amp, output bit any_sat);
        longint acc;
        bit s = 0;
        for (int i = 0; i < M*K;  i++) A[i]  = rnd(-amp, amp);
        for (int i = 0; i < K*NN; i++) DB[i] = rnd(-amp, amp);
        for (int i = 0; i < M; i++)
            for (int c = 0; c < NN; c++) begin
                acc = 0;
                for (int k = 0; k < K; k++) acc += longint'(A[i*K + k]) * DB[k*NN + c];
                EXP[j][i*NN + c] = wbq(acc, q, s);
            end
        for (int i = 0; i < M; i++)
            for (int k = 0; k < K; k++)
                if (ta) DA[k*M + i] = A[i*K + k];
                else    DA[i*K + k] = A[i*K + k];
        any_sat = s;
    endtask

    // EXP[jd] = q(A (MxK, from the last make_job) * EXP[js] (KxNN)): a chained multiply
    task automatic chain_expect(input int M, input int K, input int NN, input int js, input int jd);
        longint acc;
        bit s = 0;
        for (int i = 0; i < M; i++)
            for (int c = 0; c < NN; c++) begin
                acc = 0;
                for (int k = 0; k < K; k++) acc += longint'(A[i*K + k]) * EXP[js][k*NN + c];
                EXP[jd][i*NN + c] = wbq(acc, 1'b1, s);
            end
    endtask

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
        bfm.read(LOAD_A_COUNT, v);  chk("LOAD_A_COUNT", v, ra);
        bfm.read(LOAD_B_COUNT, v);  chk("LOAD_B_COUNT", v, rb);
    endtask

    // C rows [c_row, c_row + M*NN/8) -> DMA -> compare with EXP[j]
    task automatic check_c(input string name, input int j, input int c_row, input int M, input int NN);
        int rows = M * NN / N, t = 0, bad = 0;
        dma_s2mm.clear();
        bfm.write(UNLOAD_ADDR, c_row);
        bfm.write(UNLOAD_ROWS, rows);
        while (dma_s2mm.count < rows && t < 100000) begin @(negedge clk); t++; end
        repeat (2) @(negedge clk);
        checks++;
        if (dma_s2mm.count != rows) begin
            errors++;  bad++;
            $display("  FAIL  %s: got %0d C rows, expected %0d", name, dma_s2mm.count, rows);
        end
        for (int r = 0; r < dma_s2mm.count && r < rows; r++)
            for (int l = 0; l < N; l++) begin
                checks++;
                if ($signed(dma_s2mm.data[r][l*DW +: DW]) !== EXP[j][r*N + l]) begin
                    errors++;  bad++;
                    if (bad <= 4) $display("  FAIL  %s: C[%0d][%0d] got %0d exp %0d", name,
                                           (r*N+l)/NN, (r*N+l)%NN, $signed(dma_s2mm.data[r][l*DW +: DW]),
                                           EXP[j][r*N + l]);
                end
            end
        if (bad == 0) $display("  PASS  %-44s C bit-exact (%0d rows)", name, rows);
    endtask

    // program under test (filled with  P = {i_cfg(..), i_mmul(..), i_end()};)
    logic [31:0] P[$];

    task automatic load_prog_at(input int base);
        for (int i = 0; i < P.size(); i++) bfm.write(IMEM + 4*(base + i), P[i]);
    endtask

    task automatic load_prog();
        load_prog_at(0);
    endtask

    // RUN, wait for the interrupt, read status; clears the interrupt
    task automatic run_prog(output logic [31:0] ps, output int cyc);
        int t = 0;
        bfm.write(IRQ_STAT, 1);
        bfm.write(IRQ_EN, 1);
        bfm.write(PROG_CTRL, 1);
        while (!irq && t < 500000) begin @(negedge clk); t++; end
        if (!irq) $display("  FAIL  program never raised the interrupt");
        bfm.read(PROG_STATUS, ps);
        bfm.read(CYCLES, v);
        cyc = v;
        bfm.write(IRQ_STAT, 1);
    endtask

    // program expected to fault with 'cause' at 'pc'
    task automatic expect_fault(input string name, input int cause, input int pc);
        logic [31:0] ps;
        int cyc, i0 = n_irq, e0 = errors;
        load_prog();
        run_prog(ps, cyc);
        chk({name, ": PROG_STATUS = FAULT"}, ps, 32'h4);
        bfm.read(EXC_CAUSE, v);  chk({name, ": EXC_CAUSE"}, v, cause);
        bfm.read(EXC_PC, v);     chk({name, ": EXC_PC"}, v, pc);
        chk({name, ": one interrupt"}, n_irq - i0, 1);
        if (errors == e0) $display("  PASS  %-44s cause %0d at pc %0d", name, cause, pc);
    endtask

    // ------------------------------------------------------------ test
    initial begin
        logic [31:0] ps;
        int cyc, i0, s0, e0;
        bit s1, s2, s3;

        $display("=== tb_mm_prog_system v2.2 : programs in the instruction memory ===");
        repeat (5) @(negedge clk);
        aresetn = 1;
        repeat (5) @(negedge clk);
        dma_a.gap_pct = 20;
        dma_b.gap_pct = 30;
        dma_b.seed    = 78;
        dma_s2mm.ready_pct = 70;

        bfm.read(INFO, v);        chk("INFO", v, 32'h4D08_0200);
        bfm.read(IMEM_DEPTH, v);  chk("IMEM_DEPTH", v, 64);
        bfm.write(IMEM + 4*7, 32'hDEAD_BEEF);
        bfm.read(IMEM + 4*7, v);  chk("IMEM read-back", v, 32'hDEAD_BEEF);

        // ---------------------------------------------------- 1: one MMUL
        e0 = errors;  i0 = n_irq;  s0 = n_seq_start;
        make_job(0, 16, 16, 16, 0, 1, 6000, s1);
        dma_load_ab(0, 16*16, 0, 16*16);
        P = {i_cfg(16, 16, 16), i_mmul(F_Q15, 0, 0, 0), i_end()};
        load_prog();
        run_prog(ps, cyc);
        chk("1: PROG_STATUS = DONE", ps & 32'h7, 32'h2);
        chk("1: one interrupt", n_irq - i0, 1);
        chk("1: one sequencer start", n_seq_start - s0, 1);
        bfm.read(PROG_PC, v);  chk("1: PC stops at END", v, 2);
        check_c("1: CFG + MMUL + END, 16x16x16 Q15", 0, 0, 16, 16);
        if (errors == e0) $display("  PASS  1: single-MMUL program, %0d cycles", cyc);

        // ---------------------------------------------------- 2: three MMULs, one interrupt
        e0 = errors;  i0 = n_irq;  s0 = n_seq_start;
        make_job(1, 24, 16, 32, 0, 1, 4000, s1);  dma_load_ab(0,   24*32, 0,   32*16);
        make_job(2, 16, 24,  8, 1, 1, 6000, s2);  dma_load_ab(128, 16*8,  128, 8*24);
        make_job(3,  8,  8,  8, 0, 0,  200, s3);  dma_load_ab(256, 8*8,   256, 8*8);
        P = {i_cfg(24, 16, 32), i_mmul(F_Q15,        0,   0,   0),
                    i_cfg(16, 24,  8), i_mmul(F_Q15 | F_TA, 64,  128, 128),
                    i_cfg( 8,  8,  8), i_mmul(0,            128, 256, 256),
                    i_end()};
        load_prog();
        run_prog(ps, cyc);
        chk("2: PROG_STATUS = DONE (+SAT)", ps, {28'd0, (s1 | s2 | s3), 3'b010});
        chk("2: ONE interrupt for 3 multiplies", n_irq - i0, 1);
        chk("2: three sequencer starts", n_seq_start - s0, 3);
        check_c("2a: 24x16x32 Q15",            1, 0,   24, 16);
        check_c("2b: 16x24x8 Q15, TA",         2, 64,  16, 24);
        check_c("2c: 8x8x8 integer, saturates", 3, 128, 8,  8);
        if (errors == e0) $display("  PASS  2: 3-MMUL program, %0d cycles, SAT=%0b", cyc, ps[3]);

        // ---------------------------------------------------- 3: 64x64x64
        e0 = errors;
        make_job(0, 64, 64, 64, 0, 1, 3000, s1);
        dma_load_ab(0, 64*64, 0, 64*64);
        P = {i_cfg(64, 64, 64), i_mmul(F_Q15, 0, 0, 0), i_end()};
        load_prog();
        run_prog(ps, cyc);
        chk("3: PROG_STATUS = DONE", ps & 32'h7, 32'h2);
        check_c("3: 64x64x64 Q15 program", 0, 0, 64, 64);
        if (errors == e0) $display("  PASS  3: 64x64x64 program %0d cycles (register mode ~4123)", cyc);

        // ---------------------------------------------------- 4: exceptions
        P = {i_cfg(8, 8, 8), enc(OP_VPERM, 0, 0, 0, 0), i_end()};
        expect_fault("4a: illegal opcode (VPERM not implemented)", EXC_ILLEGAL, 1);
        P = {i_cfg(8, 8, 8), 32'h0000_0000, i_end()};
        expect_fault("4b: TRAP (all-zero word)", EXC_ILLEGAL, 1);
        P = {i_cfg(12, 8, 8), i_mmul(F_Q15, 0, 0, 0), i_end()};
        expect_fault("4c: size not a multiple of 8", EXC_SIZE, 1);
        P = {i_cfg(8, 0, 8), i_mmul(F_Q15, 0, 0, 0), i_end()};
        expect_fault("4d: size 0", EXC_SIZE, 1);
        P = {i_cfg(64, 64, 64), i_mmul(F_Q15, 8, 0, 0), i_end()};
        expect_fault("4e: C does not fit (64x64 from row 8)", EXC_SIZE, 1);
        P = {i_cfg(8, 8, 8), enc(OP_MMUL, F_Q15, opnd(MEM_A, 0), opnd(MEM_A, 0), opnd(MEM_B, 0)),
                       i_end()};
        expect_fault("4f: operand in wrong memory", EXC_OPERAND, 1);
        P = {i_cfg(8, 8, 8), i_mmul(F_Q15 | F_ACC, 0, 0, 0), i_end()};
        expect_fault("4g: reserved flag ACC set", EXC_OPERAND, 1);
        P = {i_cfg(8, 8, 8), enc(OP_CFG, 1, 8, 8, 8), i_end()};
        expect_fault("4h: CFG with flags", EXC_OPERAND, 1);
        P = {};
        repeat (64) P.push_back(i_cfg(8, 8, 8));
        expect_fault("4i: no END -> PC overflow", EXC_PC_OVF, 63);

        // 4j: ABORT while a long program runs; IMEM write and START are ignored meanwhile
        e0 = errors;  i0 = n_irq;  s0 = n_seq_start;
        P = {i_cfg(64, 64, 64), i_mmul(F_Q15, 0, 0, 0), i_mmul(F_Q15, 0, 0, 0),
                    i_mmul(F_Q15, 0, 0, 0), i_mmul(F_Q15, 0, 0, 0), i_end()};
        load_prog();
        bfm.write(IRQ_STAT, 1);
        bfm.write(IRQ_EN, 1);
        bfm.write(PROG_CTRL, 1);
        repeat (1000) @(negedge clk);
        bfm.read(PROG_STATUS, v);  chk("4j: RUNNING while the program runs", v & 32'h1, 1);
        bfm.read(STATUS, v);       chk("4j: STATUS.BUSY while the program runs", v & 32'h1, 1);
        bfm.write(IMEM + 4*63, i_end());                    // must be ignored
        bfm.write(CTRL, 1);                                 // must be ignored
        bfm.write(PROG_CTRL, 2);                            // ABORT
        begin
            int t = 0;
            while (!irq && t < 100000) begin @(negedge clk); t++; end
        end
        bfm.read(PROG_STATUS, v);  chk("4j: PROG_STATUS = FAULT", v, 32'h4);
        bfm.read(EXC_CAUSE, v);    chk("4j: EXC_CAUSE = ABORT", v, EXC_ABORT);
        bfm.read(EXC_PC, v);       chk("4j: EXC_PC = next instruction", v, 2);
        chk("4j: only the running MMUL was started", n_seq_start - s0, 1);
        chk("4j: one interrupt", n_irq - i0, 1);
        bfm.read(IMEM + 4*63, v);  chk("4j: IMEM write ignored while running", v, i_cfg(8, 8, 8));
        bfm.write(IRQ_STAT, 1);
        if (errors == e0) $display("  PASS  %-44s cause 5 at pc 2, no extra START", "4j: ABORT during a 64^3 MMUL");

        // ---------------------------------------------------- 5: register mode still works
        e0 = errors;  i0 = n_irq;
        make_job(0, 16, 16, 16, 0, 1, 6000, s1);
        dma_load_ab(0, 16*16, 0, 16*16);
        bfm.write(DIM_M, 16);  bfm.write(DIM_N, 16);  bfm.write(DIM_K, 16);
        bfm.write(A_BASE, 0);  bfm.write(B_BASE, 0);  bfm.write(C_BASE, 0);
        bfm.write(OPTIONS, 1);
        bfm.write(IRQ_STAT, 1);
        bfm.write(CTRL, 1);
        begin
            int t = 0;
            while (!irq && t < 100000) begin @(negedge clk); t++; end
        end
        bfm.read(STATUS, v);  chk("5: STATUS DONE, no ERR", v & 32'hA, 32'h2);
        chk("5: one interrupt", n_irq - i0, 1);
        bfm.write(IRQ_STAT, 1);
        check_c("5: register-mode START after programs", 0, 0, 16, 16);
        if (errors == e0) $display("  PASS  5: register mode unchanged");

        // ==================================================== v2.4: MOV, PROG_ENTRY
        // ---------------------------------------------------- 6: MMUL -> MOV C->B -> MMUL
        e0 = errors;  i0 = n_irq;  s0 = n_seq_start;
        make_job(0, 16, 16, 16, 0, 1, 6000, s1);            // EXP[0] = C1 = A * B
        dma_load_ab(0, 16*16, 0, 16*16);
        chain_expect(16, 16, 16, 0, 1);                     // EXP[1] = C2 = A * C1
        P = {i_cfg(16, 16, 16),
             i_mmul(F_Q15, 0, 0, 0),                        // C[0]   = A * B
             i_mov(MEM_B, 256, MEM_C, 0, 32),               // B[256] <- C[0], 32 rows
             i_mmul(F_Q15, 64, 0, 256),                     // C[64]  = A * C1
             i_end()};
        load_prog();
        run_prog(ps, cyc);
        chk("6: PROG_STATUS = DONE", ps & 32'h7, 32'h2);
        chk("6: one interrupt", n_irq - i0, 1);
        chk("6: two sequencer starts (MOV is not a multiply)", n_seq_start - s0, 2);
        check_c("6a: C1 = A * B",                        0, 0,  16, 16);
        check_c("6b: C2 = A * C1, C1 moved C->B in PL",  1, 64, 16, 16);
        if (errors == e0) $display("  PASS  6: MMUL -> MOV -> MMUL chain, %0d cycles", cyc);

        // ---------------------------------------------------- 7: MOV in all six directions
        e0 = errors;
        for (int i = 0; i < 16*N; i++) begin DA[i] = rnd(-30000, 30000); EXP[2][i] = DA[i]; end
        dma_load_ab(0, 16*N, 0, 0);                         // 16 rows into A[0]
        P = {i_mov(MEM_B,  64, MEM_A,   0, 16),             // A -> B
             i_mov(MEM_A,  96, MEM_B,  64, 16),             // B -> A
             i_mov(MEM_C, 160, MEM_A,  96, 16),             // A -> C
             i_mov(MEM_B, 128, MEM_C, 160, 16),             // C -> B
             i_mov(MEM_C, 208, MEM_B, 128, 16),             // B -> C
             i_mov(MEM_A, 304, MEM_C, 208, 16),             // C -> A
             i_mov(MEM_C, 320, MEM_A, 304, 16),             // A -> C
             i_end()};
        load_prog();
        run_prog(ps, cyc);
        chk("7: PROG_STATUS = DONE", ps & 32'h7, 32'h2);
        check_c("7a: A->B->A->C",            2, 160, 16, N);
        check_c("7b: ... ->C->B->C",         2, 208, 16, N);
        check_c("7c: ... ->C->A->C",         2, 320, 16, N);
        if (errors == e0) $display("  PASS  7: MOV A<->B, A<->C, B<->C, 7 MOVs of 16 rows in %0d cycles", cyc);

        // ---------------------------------------------------- 8: full-memory MOV
        e0 = errors;
        for (int i = 0; i < MAXE; i++) begin DA[i] = rnd(-32768, 32767); EXP[3][i] = DA[i]; end
        dma_load_ab(0, MAXE, 0, 0);                         // all 512 rows of A
        P = {i_mov(MEM_C, 0, MEM_A, 0, 512), i_end()};
        load_prog();
        run_prog(ps, cyc);
        chk("8: PROG_STATUS = DONE", ps & 32'h7, 32'h2);
        check_c("8: 512 rows A -> C", 3, 0, 64, 64);
        if (errors == e0) $display("  PASS  8: 512-row MOV in %0d cycles (%.3f clocks / row)", cyc, cyc / 512.0);

        // ---------------------------------------------------- 9: MOV exceptions
        P = {i_cfg(8, 8, 8), i_mov(MEM_C, 64, MEM_C, 0, 8), i_end()};
        expect_fault("9a: MOV C -> C (same memory)", EXC_OPERAND, 1);
        P = {i_cfg(8, 8, 8), enc(OP_MOV, 0, opnd(MEM_S, 0), opnd(MEM_C, 0), 1), i_end()};
        expect_fault("9b: MOV to the scalar memory", EXC_OPERAND, 1);
        P = {i_cfg(8, 8, 8), enc(OP_MOV, 1, opnd(MEM_B, 0), opnd(MEM_C, 0), 1), i_end()};
        expect_fault("9c: MOV with flags", EXC_OPERAND, 1);
        P = {i_cfg(8, 8, 8), enc(OP_MOV, 0, opnd(MEM_B, 0), opnd(MEM_C, 0), 0), i_end()};
        expect_fault("9d: MOV of 0 slots", EXC_SIZE, 1);
        P = {i_cfg(8, 8, 8), i_mov(MEM_B, 480, MEM_C, 0, 64), i_end()};
        expect_fault("9e: destination past the end", EXC_SIZE, 1);
        P = {i_cfg(8, 8, 8), i_mov(MEM_B, 0, MEM_C, 448, 128), i_end()};
        expect_fault("9f: source past the end", EXC_SIZE, 1);
        P = {i_cfg(8, 8, 8), enc(OP_MOV, 0, opnd(MEM_B, 0), opnd(MEM_C, 0), 65), i_end()};
        expect_fault("9g: more than 64 slots", EXC_SIZE, 1);

        // ---------------------------------------------------- 10: PROG_ENTRY
        e0 = errors;
        P = {i_cfg(8, 8, 8), i_end()};                      // program at 0
        load_prog_at(0);
        P = {i_mov(MEM_C, 400, MEM_A, 0, 16), i_end()};     // program at 20 (A[0] = test 8 data)
        load_prog_at(20);
        bfm.write(PROG_ENTRY, 20);
        bfm.read(PROG_ENTRY, v);  chk("10: PROG_ENTRY read-back", v, 20);
        run_prog(ps, cyc);
        chk("10: PROG_STATUS = DONE", ps & 32'h7, 32'h2);
        bfm.read(PROG_PC, v);     chk("10: stopped at the END at 21", v, 21);
        check_c("10: program at entry 20 ran", 3, 400, 16, N);
        bfm.write(PROG_ENTRY, 0);
        run_prog(ps, cyc);
        bfm.read(PROG_PC, v);     chk("10: entry 0 runs the first program", v, 1);
        bfm.write(PROG_ENTRY, 64);                          // beyond the 64-word memory
        P = {};
        expect_fault("10: PROG_ENTRY = 64 -> PC fault", EXC_PC_OVF, 64);
        bfm.write(PROG_ENTRY, 0);
        if (errors == e0) $display("  PASS  10: two resident programs, PROG_ENTRY");

        // ---------------------------------------------------- 11: v2.5 vector lanes (PE row 0)
        e0 = errors;
        for (int i = 0; i < 16*N; i++) begin DA[i] = rnd(-20000, 20000); DB[i] = rnd(-20000, 20000); end
        dma_load_ab(0, 16*N, 0, 16*N);                      // x = A rows 0..15, y = B rows 0..15
        for (int i = 0; i < 16*N; i++) begin
            EXP[0][i] = vref(1, 0, 0,      DA[i], DB[i]);   // VADD
            EXP[1][i] = vref(2, 0, 0,      DA[i], DB[i]);   // VSUB
            EXP[2][i] = vref(3, 1, 0,      DA[i], DB[i]);   // VMUL  Q15
            EXP[3][i] = vref(4, 1, -12345, DA[i], DB[i]);   // VAXPY Q15
        end
        P = {i_cfg(16, 8, 8),
             i_vec(OP_VADD,  0,     MEM_C,  0, MEM_A, 0, MEM_B, 0),
             i_vec(OP_VSUB,  0,     MEM_C, 16, MEM_A, 0, MEM_B, 0),
             i_vec(OP_VMUL,  F_Q15, MEM_C, 32, MEM_A, 0, MEM_B, 0),
             i_sets(-12345),
             i_vec(OP_VAXPY, F_Q15, MEM_C, 48, MEM_A, 0, MEM_B, 0),
             i_end()};
        load_prog();
        s0 = n_seq_start;  i0 = n_irq;
        run_prog(ps, cyc);
        chk("11: PROG_STATUS = DONE", ps & 32'h7, 32'h2);
        chk("11: PROG_STATUS.SAT (x + y overflows)", (ps >> 3) & 1, 1);
        chk("11: one interrupt", n_irq - i0, 1);
        chk("11: no sequencer start (lanes only)", n_seq_start - s0, 0);
        check_c("11a: VADD  x + y",          0,  0, 16, N);
        check_c("11b: VSUB  x - y",          1, 16, 16, N);
        check_c("11c: VMUL  x * y (Q15)",    2, 32, 16, N);
        check_c("11d: VAXPY s*x + y (Q15)",  3, 48, 16, N);
        if (errors == e0) $display("  PASS  11a-d: VADD VSUB VMUL VAXPY on PE row 0, 4 x 16 rows in %0d cycles", cyc);

        // destination in the memory of a source (shared port) and in place
        e0 = errors;
        for (int i = 0; i < 16*N; i++) begin
            EXP[0][i] = vref(4, 0, 3, DA[i], DB[i]);        // VAXPY integer, s = 3 -> B row 128
            EXP[1][i] = vref(1, 0, 0, DA[i], DB[i]);        // VADD in place -> A rows 0..15
        end
        P = {i_cfg(16, 8, 8),
             i_sets(3),
             i_vec(OP_VAXPY, 0, MEM_B, 128, MEM_A, 0, MEM_B, 0),     // destination shares B with y
             i_mov(MEM_C, 64, MEM_B, 128, 16),
             i_vec(OP_VADD,  0, MEM_A,   0, MEM_A, 0, MEM_B, 0),     // in place: destination = x
             i_mov(MEM_C, 96, MEM_A, 0, 16),
             i_end()};
        load_prog();
        run_prog(ps, cyc);
        chk("11e: PROG_STATUS = DONE", ps & 32'h7, 32'h2);
        check_c("11e: VAXPY integer, destination in y's memory", 0, 64, 16, N);
        check_c("11f: VADD in place (destination = x)",          1, 96, 16, N);
        if (errors == e0) $display("  PASS  11e-f: shared-port and in-place vector ops");

        // throughput: 64 rows, separate memories vs destination sharing a source port
        P = {i_cfg(64, 8, 8), i_vec(OP_VADD, 0, MEM_C, 0, MEM_A, 0, MEM_B, 0), i_end()};
        load_prog();
        run_prog(ps, cyc);
        chk("11g: PROG_STATUS = DONE", ps & 32'h7, 32'h2);
        begin
            int cyc2;
            P = {i_cfg(64, 8, 8), i_vec(OP_VADD, 0, MEM_B, 256, MEM_A, 0, MEM_B, 0), i_end()};
            load_prog();
            run_prog(ps, cyc2);
            chk("11g: PROG_STATUS = DONE (shared port)", ps & 32'h7, 32'h2);
            $display("  INFO  11g: 64-row VADD: %0d cycles (separate memories), %0d cycles (destination shares a port)",
                     cyc, cyc2);
        end

        // exceptions
        P = {i_cfg(16, 8, 8), i_vec(OP_VADD, 0, MEM_C, 0, MEM_A, 0, MEM_A, 64), i_end()};
        expect_fault("11h: x and y in the same memory", EXC_OPERAND, 1);
        P = {i_cfg(16, 8, 8), i_vec(OP_VADD, F_Q15, MEM_C, 0, MEM_A, 0, MEM_B, 0), i_end()};
        expect_fault("11i: VADD with the Q15 flag", EXC_OPERAND, 1);
        P = {i_cfg(16, 8, 8), i_vec(OP_VMUL, F_TA, MEM_C, 0, MEM_A, 0, MEM_B, 0), i_end()};
        expect_fault("11j: VMUL with a reserved flag", EXC_OPERAND, 1);
        P = {i_cfg(16, 8, 8), i_vec(OP_VSUB, 0, MEM_S, 0, MEM_A, 0, MEM_B, 0), i_end()};
        expect_fault("11k: destination in the scalar memory", EXC_OPERAND, 1);
        P = {i_cfg(64, 64, 8), i_vec(OP_VADD, 0, MEM_C, 8, MEM_A, 0, MEM_B, 0), i_end()};
        expect_fault("11l: block past the end of C", EXC_SIZE, 1);
        P = {i_cfg(12, 8, 8), i_vec(OP_VADD, 0, MEM_C, 0, MEM_A, 0, MEM_B, 0), i_end()};
        expect_fault("11m: M not a multiple of 8", EXC_SIZE, 1);
        P = {enc(OP_SETS, 1, 0, 0, 5), i_end()};
        expect_fault("11n: SETS with flags", EXC_OPERAND, 0);

        // ---------------------------------------------------- 12: MMUL -> VADD -> MMUL in one program
        e0 = errors;
        make_job(0, 16, 16, 16, 0, 1, 6000, s1);            // EXP[0] = C1 = A * B (Q15)
        dma_load_ab(0, 16*16, 0, 16*16);
        for (int i = 0; i < 16*16; i++) EXP[1][i] = vref(1, 0, 0, EXP[0][i], DB[i]);   // C1 + B
        P = {i_cfg(16, 16, 16),
             i_mmul(F_Q15, 0, 0, 0),                        // C[0]   = A * B   (row 0 = PEs)
             i_vec(OP_VADD, 0, MEM_A, 256, MEM_C, 0, MEM_B, 0),   // A[256] = C1 + B (row 0 = lanes)
             i_mov(MEM_C, 128, MEM_A, 256, 32),
             i_mmul(F_Q15, 192, 0, 0),                      // C[192] = A * B again (row 0 = PEs)
             i_end()};
        load_prog();
        s0 = n_seq_start;  i0 = n_irq;
        run_prog(ps, cyc);
        chk("12: PROG_STATUS = DONE", ps & 32'h7, 32'h2);
        chk("12: one interrupt", n_irq - i0, 1);
        chk("12: two sequencer starts", n_seq_start - s0, 2);
        check_c("12a: MMUL before the vector op",     0,   0, 16, 16);
        check_c("12b: VADD on the MMUL result",       1, 128, 16, 16);
        check_c("12c: MMUL after the vector op",      0, 192, 16, 16);
        if (errors == e0) $display("  PASS  12: PE row 0 switches MMUL -> lanes -> MMUL, %0d cycles", cyc);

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
