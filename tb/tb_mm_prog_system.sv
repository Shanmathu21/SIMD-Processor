`timescale 1ns/1ps
// ============================================================================
// tb_mm_prog_system (v2.2 / v2.4 / v2.5 / v2.7) - program mode through the whole PL datapath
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
//  v2.5 (vector lanes on PE row 0):
//  11  VADD, VSUB, VMUL, VAXPY bit-exact, shared port, in place, throughput,
//      vector exceptions; v2.9: 8x1, 4x2, 1x24, 12x8 (any M x N of whole rows)
//  12  MMUL -> VADD -> MMUL in one program (PE row 0 switches roles)
//  v2.7 (LOOP, WAIT, SIGNAL, PP):
//  13  LOOP + SIGNAL: 5 passes, 5 signals, the program keeps running
//  14  nested loops: shared end address, different ends, 4 levels
//  15  streaming: 4 chunks, each WAITs for its DMA load (event 6), MMUL and
//      MOV with PP alternate between the BRAM halves, SIGNAL frees a half,
//      the testbench loads chunk k after SIGNAL k-2 (ping/pong)
//  16  WAIT blocks until the ARM event, events are counters
//  17  exceptions: WAIT timeout, 5th nested LOOP, count 0, end before the
//      LOOP, inner loop past the outer end, event > 7, ABORT during a WAIT
//  18  v2.5 + v2.7: a VADD with PP inside a streamed loop (the vector
//      lanes follow the ping/pong halves like MMUL and MOV)
//  19  v2.8 VSHIFT: shifted copies, PP, exceptions
//  20  application: the complex Block-LMS beamformer of sw/bf/bf_prog.c
//      (8 antennas, 8 beams, 3 blocks of 16 snapshots streamed with LOOP,
//      WAIT, PP and SIGNAL; MMUL TA with K = 24, VSUB A - C -> B), final
//      weights and the last error block bit-exact against the same integer
//      maths in the testbench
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
                            PROG_ENTRY = 12'h68, EVENT = 12'h6C, SIG_FLAGS = 12'h70,
                            SIG_COUNT = 12'h74, IMEM = 12'h400;
    // instruction set (mm_prog_ctrl.v)
    localparam int OP_TRAP = 0, OP_END = 1, OP_CFG = 2, OP_MOV = 4, OP_SETS = 3, OP_VADD = 5, OP_VSUB = 6, OP_VMUL = 7, OP_VAXPY = 8, OP_VSHIFT = 9, OP_MMUL = 10, OP_MTRANS = 11,
                   OP_LOOP = 12, OP_WAIT = 13, OP_SIGNAL = 14;
    localparam int F_Q15 = 1, F_TA = 2, F_ACC = 4, F_PP = 8;
    localparam int PP_A = 1, PP_B = 2, PP_C = 4, EV_LOAD_A = 6;
    localparam int EXC_LOOP = 6, EXC_TIMEOUT = 7;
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

    // test 20: beamformer (sw/bf/bf_prog.c) - blocks as DMA 0 sends them
    // (32 rows of BF_LC values: Re d, Im x, Re x, Im d), weights [Im w; Re w] x 8 beams
    localparam int BF_LC = 16, BF_NBK = 3, BF_MU = 3000, BF_U = 40 + 2*BF_LC;
    logic signed [DW-1:0] BFX [0:BF_NBK-1][0:32*BF_LC-1];
    logic signed [DW-1:0] BFW [0:15][0:7];
    logic signed [DW-1:0] BFWN[0:7][0:7];                  // -Im w as VSUB writes it
    logic signed [DW-1:0] BFRT[0:BF_LC-1][0:7];            // Re y - Re d of the last block
    logic signed [DW-1:0] BFRB[0:BF_LC-1][0:7];            // Im y - Im d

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
    // v2.7
    function automatic logic [31:0] i_mov_pp(input int dst_mem, input int dst_row,
                                             input int src_mem, input int src_row, input int rows);
        i_mov_pp = enc(OP_MOV, F_PP, opnd(dst_mem, dst_row), opnd(src_mem, src_row), rows / N);
    endfunction
    function automatic logic [31:0] i_loop(input int count, input int end_pc, input int ppmask);
        i_loop = enc(OP_LOOP, ppmask, count, end_pc, 0);
    endfunction
    function automatic logic [31:0] i_wait(input int ev, input int tmo1024);
        i_wait = enc(OP_WAIT, 0, ev, (tmo1024 >> 8) & 8'hFF, tmo1024 & 8'hFF);
    endfunction
    function automatic logic [31:0] i_signal(input int n);
        i_signal = enc(OP_SIGNAL, 0, n, 0, 0);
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
    // v2.8 VSHIFT: RD = destination, RS1 = source, RS2 = shift k in values
    function automatic logic [31:0] i_vshift(input int fl, input int dm, input int dr,
                                             input int sm, input int sr, input int k);
        return enc(OP_VSHIFT, fl, opnd(dm, dr), opnd(sm, sr), k);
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
        chk({name, ": PROG_STATUS = FAULT"}, ps & 32'h1F, 32'h4);   // bits 7:5 = loop depth
        bfm.read(EXC_CAUSE, v);  chk({name, ": EXC_CAUSE"}, v, cause);
        bfm.read(EXC_PC, v);     chk({name, ": EXC_PC"}, v, pc);
        chk({name, ": one interrupt"}, n_irq - i0, 1);
        if (errors == e0) $display("  PASS  %-44s cause %0d at pc %0d", name, cause, pc);
    endtask

    // v2.7: start a program without waiting (SIGNALs raise the interrupt on the way)
    task automatic start_prog();
        bfm.write(IRQ_STAT, 1);
        bfm.write(IRQ_EN, 1);
        bfm.write(PROG_CTRL, 1);
    endtask

    // wait for END / fault: clear the interrupt first, then look at PROG_STATUS
    task automatic wait_end(output logic [31:0] ps, output int cyc);
        int t = 0;
        forever begin
            while (!irq && t < 2000000) begin @(negedge clk); t++; end
            bfm.write(IRQ_STAT, 1);
            bfm.read(PROG_STATUS, ps);
            if (!ps[0] || t >= 2000000) break;
        end
        if (ps[0]) $display("  FAIL  program still running (timeout)");
        bfm.read(CYCLES, v);
        cyc = v;
    endtask

    task automatic run_to_end(output logic [31:0] ps, output int cyc);
        start_prog();
        wait_end(ps, cyc);
    endtask

    // poll SIG_COUNT until it reaches n
    task automatic wait_sig(input int n);
        int t = 0;
        do begin bfm.read(SIG_COUNT, v); t++; end while (v < n && t < 50000);
        if (v < n) begin errors++; $display("  FAIL  SIG_COUNT stayed at %0d, waited for %0d", v, n); end
    endtask

    // chunk k (EXP[k], 16 rows) -> Matrix A at 'row' through DMA 0 (counts as event 6)
    task automatic load_chunk(input int k, input int row);
        for (int i = 0; i < 16*N; i++) DA[i] = EXP[k][i];
        dma_load_ab(row, 16*N, 0, 0);
    endtask

    // test 20: beamformer block k -> Matrix A at 'row' through DMA 0 (event 6)
    task automatic bf_load_block(input int k, input int row);
        for (int i = 0; i < 32*BF_LC; i++) DA[i] = BFX[k][i];
        dma_load_ab(row, 32*BF_LC, 0, 0);
    endtask

    // test 20: one block of the beamformer, the same integer maths as the program
    // (and as ref_block() in bf_prog.c): R = y - d, G = [Im x; Re x] R, W update, -Im w
    task automatic bf_ref_block(input int k);
        logic signed [DW-1:0] g1[0:15][0:7];
        logic signed [DW-1:0] g2[0:15][0:7];
        longint at, ab, s1, s2, acc;
        bit s = 0;
        for (int n = 0; n < BF_LC; n++)
            for (int b = 0; b < 8; b++) begin
                at = -32768 * longint'(BFX[k][b*BF_LC + n]);           // - Re d
                ab = -32768 * longint'(BFX[k][(24 + b)*BF_LC + n]);    // - Im d
                for (int m = 0; m < 8; m++) begin
                    at += longint'(BFX[k][(8 + m)*BF_LC + n]) * BFW[m][b]       // Im x * Im w
                        + longint'(BFX[k][(16 + m)*BF_LC + n]) * BFW[8 + m][b]; // Re x * Re w
                    ab += longint'(BFX[k][(8 + m)*BF_LC + n]) * BFW[8 + m][b]   // Im x * Re w
                        + longint'(BFX[k][(16 + m)*BF_LC + n]) * BFWN[m][b];    // Re x * -Im w
                end
                BFRT[n][b] = wbq(at, 1'b1, s);
                BFRB[n][b] = wbq(ab, 1'b1, s);
            end
        for (int r = 0; r < 16; r++)
            for (int b = 0; b < 8; b++) begin
                s1 = 0;
                s2 = 0;
                for (int n = 0; n < BF_LC; n++) begin
                    s1 += longint'(BFX[k][(8 + r)*BF_LC + n]) * BFRT[n][b];
                    s2 += longint'(BFX[k][(8 + r)*BF_LC + n]) * BFRB[n][b];
                end
                g1[r][b] = wbq(s1, 1'b1, s);
                g2[r][b] = wbq(s2, 1'b1, s);
            end
        for (int r = 0; r < 16; r++)
            for (int b = 0; b < 8; b++) begin
                acc = 32768 * longint'(BFW[r][b]) - longint'(BF_MU) * g1[r][b];
                if (r < 8) acc += longint'(BF_MU) * g2[r + 8][b];   // Im w: + mu Re x . Im r
                else       acc -= longint'(BF_MU) * g2[r - 8][b];   // Re w: - mu Im x . Im r
                BFW[r][b] = wbq(acc, 1'b1, s);
            end
        for (int m = 0; m < 8; m++)
            for (int b = 0; b < 8; b++) BFWN[m][b] = vref(2, 1'b0, 0, 0, BFW[m][b]);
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
        P = {i_cfg(8, 8, 8), enc(OP_MTRANS, 0, 0, 0, 0), i_end()};
        expect_fault("4a: illegal opcode (MTRANS not implemented)", EXC_ILLEGAL, 1);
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
        P = {i_cfg(3, 5, 8), i_vec(OP_VADD, 0, MEM_C, 0, MEM_A, 0, MEM_B, 0), i_end()};
        expect_fault("11m: M*N = 15, not whole rows (v2.9)", EXC_SIZE, 1);
        P = {i_cfg(8, 0, 8), i_vec(OP_VADD, 0, MEM_C, 0, MEM_A, 0, MEM_B, 0), i_end()};
        expect_fault("11m: N = 0", EXC_SIZE, 1);
        P = {i_cfg(3, 5, 8), i_vshift(0, MEM_C, 0, MEM_A, 0, 1), i_end()};
        expect_fault("11m: VSHIFT M*N = 15", EXC_SIZE, 1);

        // ---------------------------------------------------- 11o-s (v2.9): any M x N of whole rows
        // C rows 128..143 are first filled by a 16-row VSUB; the small ops then write
        // single rows inside that block, so a write past their size would show up.
        e0 = errors;
        dma_load_ab(0, 16*N, 0, 16*N);                      // fresh x = DA, y = DB (rows 0..15)
        P = {i_cfg(16, 8, 8), i_vec(OP_VSUB, 0, MEM_C, 128, MEM_A, 0, MEM_B, 0), i_end()};
        load_prog();
        run_prog(ps, cyc);
        chk("11o: setup VSUB DONE", ps & 32'h7, 32'h2);
        for (int i = 0; i < 16*N; i++) begin
            EXP[0][i] = vref(2, 0, 0, DA[i], DB[i]);        // C128..143 = x - y ...
            EXP[1][i] = vref(1, 0, 0, DA[i], DB[i]);        // x + y
        end
        for (int l = 0; l < N; l++) begin
            EXP[0][0*N + l] = vref(1, 0, 0, DA[l], DB[l]);  // ... except row 128 = 8x1 VADD of row 0
            EXP[0][8*N + l] = vref(3, 1, 0, DA[l], DB[l]);  // ... and row 136 = 4x2 VMUL (Q15) of row 0
        end
        P = {i_cfg(8, 1, 8),  i_vec(OP_VADD, 0,     MEM_C, 128, MEM_A, 0, MEM_B, 0),   // 8x1  -> 1 row
             i_cfg(4, 2, 8),  i_vec(OP_VMUL, F_Q15, MEM_C, 136, MEM_A, 0, MEM_B, 0),   // 4x2  -> 1 row
             i_cfg(1, 24, 8), i_vec(OP_VADD, 0,     MEM_C, 160, MEM_A, 0, MEM_B, 0),   // 1x24 -> 3 rows
             i_cfg(12, 8, 8), i_vec(OP_VADD, 0,     MEM_C, 176, MEM_A, 0, MEM_B, 0),   // 12x8 -> 12 rows
             i_end()};
        load_prog();
        run_prog(ps, cyc);
        chk("11o: PROG_STATUS = DONE", ps & 32'h7, 32'h2);
        check_c("11o: 8x1 + 4x2 rows, neighbours untouched", 0, 128, 16, N);
        check_c("11p: 1x24 VADD (3 rows)",                    1, 160,  3, N);
        check_c("11q: 12x8 VADD (12 rows)",                   1, 176, 12, N);
        begin
            int c81, c88;
            P = {i_cfg(8, 1, 8), i_vec(OP_VADD, 0, MEM_C, 192, MEM_A, 0, MEM_B, 0), i_end()};
            load_prog();  run_prog(ps, c81);
            chk("11r: 8x1 VADD DONE", ps & 32'h7, 32'h2);
            P = {i_cfg(8, 8, 8), i_vec(OP_VADD, 0, MEM_C, 192, MEM_A, 0, MEM_B, 0), i_end()};
            load_prog();  run_prog(ps, c88);
            chk("11r: 8x8 VADD DONE", ps & 32'h7, 32'h2);
            $display("  INFO  11r: VADD 8x1 (1 row): %0d cycles, 8x8 (8 rows): %0d cycles", c81, c88);
        end
        if (errors == e0) $display("  PASS  11o-r: vector ops on any M x N of whole rows (v2.9)");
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

        // ==================================================== v2.7: LOOP, WAIT, SIGNAL, PP
        // ---------------------------------------------------- 13: LOOP + SIGNAL
        e0 = errors;
        P = {i_loop(5, 1, 0), i_signal(0), i_end()};
        load_prog();
        run_to_end(ps, cyc);
        chk("13: PROG_STATUS = DONE, loop depth 0", ps & 32'hFF, 32'h2);
        bfm.read(SIG_COUNT, v);  chk("13: 5 passes -> SIG_COUNT 5", v, 5);
        bfm.read(SIG_FLAGS, v);  chk("13: SIG_FLAGS bit 0", v, 32'h1);
        bfm.write(SIG_FLAGS, 1);
        bfm.read(SIG_FLAGS, v);  chk("13: SIG_FLAGS W1C", v, 0);
        bfm.read(PROG_PC, v);    chk("13: stopped at END", v, 2);
        if (errors == e0) $display("  PASS  13: LOOP 5 x SIGNAL, program kept running, %0d cycles", cyc);

        // ---------------------------------------------------- 14: nested loops
        e0 = errors;
        P = {i_loop(3, 2, 0), i_loop(4, 2, 0), i_signal(1), i_end()};          // same end address
        load_prog();
        run_to_end(ps, cyc);
        bfm.read(SIG_COUNT, v);  chk("14a: 3 x 4 passes, shared end", v, 12);
        P = {i_loop(2, 4, 0), i_signal(2), i_loop(3, 3, 0), i_signal(3), i_signal(4), i_end()};
        load_prog();
        run_to_end(ps, cyc);
        bfm.read(SIG_COUNT, v);  chk("14b: 2 x (1 + 3 + 1) signals", v, 10);
        bfm.read(SIG_FLAGS, v);  chk("14b: SIG_FLAGS bits 2, 3, 4", v, 32'h1C);
        P = {i_loop(2, 4, 0), i_loop(2, 4, 0), i_loop(2, 4, 0), i_loop(2, 4, 0), i_signal(0), i_end()};
        load_prog();
        run_to_end(ps, cyc);
        bfm.read(SIG_COUNT, v);  chk("14c: 4 levels, 2^4 passes", v, 16);
        chk("14c: DONE, depth back to 0", ps & 32'hFF, 32'h2);
        if (errors == e0) $display("  PASS  14: nested loops (shared end, different ends, 4 levels)");

        // ---------------------------------------------------- 15: streaming with ping/pong
        // C[0|256] = A[0|256] * I (integer) and C[128|384] <- A[0|256]: on every second
        // pass A and C use the upper half. Each pass WAITs for its DMA load (event 6).
        e0 = errors;
        for (int i = 0; i < 64; i++) DB[i] = (i / N == i % N) ? 1 : 0;        // 8x8 identity
        dma_load_ab(0, 0, 504, 64);                                          // -> B rows 504..511
        for (int k = 0; k < 4; k++)
            for (int i = 0; i < 16*N; i++) EXP[k][i] = rnd(-32768, 32767);
        bfm.write(EVENT, 32'h0000_FF00);                                     // clear all events
        bfm.read(EVENT, v);  chk("15: events cleared", v, 0);
        P = {i_cfg(16, 8, 8),                                  // 0
             i_loop(4, 5, PP_A | PP_C),                        // 1: 4 chunks, A and C ping/pong
             i_wait(EV_LOAD_A, 0),                             // 2: chunk loaded?
             i_mmul(F_PP, 0, 0, 504),                          // 3: C[0|256] = A[0|256] * I
             i_mov_pp(MEM_C, 128, MEM_A, 0, 16),               // 4: C[128|384] <- A[0|256]
             i_signal(0),                                      // 5: this half of A is free
             i_end()};                                         // 6
        load_prog();
        load_chunk(0, 0);                                      // before RUN: event 6 = 1
        start_prog();
        load_chunk(1, 256);                                    // other half, while chunk 0 runs
        for (int k = 2; k < 4; k++) begin
            wait_sig(k - 1);                                   // chunk k-2 is done with this half
            load_chunk(k, (k & 1) * 256);
        end
        wait_end(ps, cyc);
        chk("15: PROG_STATUS = DONE", ps & 32'hFF, 32'h2);
        bfm.read(SIG_COUNT, v);  chk("15: 4 chunks signalled", v, 4);
        bfm.read(EVENT, v);      chk("15: all 4 load events taken", v[27:24], 0);
        check_c("15a: chunk 2, MMUL into C[0]",   2, 0,   16, N);
        check_c("15b: chunk 3, MMUL into C[256]", 3, 256, 16, N);
        check_c("15c: chunk 2, MOV into C[128]",  2, 128, 16, N);
        check_c("15d: chunk 3, MOV into C[384]",  3, 384, 16, N);
        if (errors == e0) $display("  PASS  15: 4-chunk stream, WAIT on DMA, PP halves, %0d cycles", cyc);

        // ---------------------------------------------------- 16: WAIT on an ARM event
        e0 = errors;
        bfm.write(EVENT, 32'h0000_FF00);
        P = {i_wait(5, 0), i_signal(7), i_end()};
        load_prog();
        start_prog();
        repeat (300) @(negedge clk);
        bfm.read(PROG_STATUS, v);  chk("16: RUNNING + WAITING", v & 32'h13, 32'h11);
        bfm.read(SIG_COUNT, v);    chk("16: nothing signalled yet", v, 0);
        bfm.write(EVENT, 32'h0000_0020);                       // event 5 + 1
        wait_end(ps, cyc);
        chk("16: DONE after the event", ps & 32'h7, 32'h2);
        bfm.read(SIG_FLAGS, v);    chk("16: SIG_FLAGS bit 7", v, 32'h80);
        // events count: two before RUN satisfy two WAITs
        bfm.write(EVENT, 32'h0000_0020);
        bfm.write(EVENT, 32'h0000_0020);
        bfm.read(EVENT, v);        chk("16: event 5 counted twice", v[23:20], 2);
        P = {i_wait(5, 0), i_wait(5, 0), i_end()};
        load_prog();
        run_to_end(ps, cyc);
        chk("16: two WAITs passed", ps & 32'h7, 32'h2);
        bfm.read(EVENT, v);        chk("16: event 5 used up", v[23:20], 0);
        if (errors == e0) $display("  PASS  16: WAIT blocks until the event, events are counters");

        // ---------------------------------------------------- 17: v2.7 exceptions
        bfm.write(EVENT, 32'h0000_FF00);
        P = {i_wait(4, 1), i_end()};
        expect_fault("17a: WAIT timeout (1024 clocks)", EXC_TIMEOUT, 0);
        P = {i_loop(2, 5, 0), i_loop(2, 5, 0), i_loop(2, 5, 0), i_loop(2, 5, 0), i_loop(2, 5, 0),
             i_signal(0), i_end()};
        expect_fault("17b: fifth nested LOOP", EXC_LOOP, 4);
        P = {i_loop(0, 1, 0), i_signal(0), i_end()};
        expect_fault("17c: LOOP count 0", EXC_SIZE, 0);
        P = {i_cfg(8, 8, 8), i_loop(2, 1, 0), i_end()};
        expect_fault("17d: LOOP end not after the LOOP", EXC_OPERAND, 1);
        P = {i_loop(2, 2, 0), i_loop(2, 3, 0), i_signal(0), i_signal(1), i_end()};
        expect_fault("17e: inner loop ends after the outer", EXC_LOOP, 1);
        P = {enc(OP_WAIT, 0, 9, 0, 0), i_end()};
        expect_fault("17f: WAIT for event 9", EXC_OPERAND, 0);
        begin
            e0 = errors;  i0 = n_irq;
            P = {i_wait(3, 0), i_end()};
            load_prog();
            start_prog();
            repeat (200) @(negedge clk);
            bfm.write(PROG_CTRL, 2);                           // ABORT while waiting
            wait_end(ps, cyc);
            chk("17g: PROG_STATUS = FAULT", ps & 32'h1F, 32'h4);
            bfm.read(EXC_CAUSE, v);  chk("17g: EXC_CAUSE = ABORT", v, EXC_ABORT);
            bfm.read(EXC_PC, v);     chk("17g: EXC_PC = the WAIT", v, 0);
            if (errors == e0) $display("  PASS  %-44s cause 5 at pc 0", "17g: ABORT during a WAIT");
        end
        bfm.write(EVENT, 32'h0000_FF00);

        // ---------------------------------------------------- 18: v2.5 + v2.7: vector op in a stream
        // C[0|256] = A[0|256] + B[0] with VADD + PP: the lanes on PE row 0 follow the
        // ping/pong halves like MMUL and MOV. Chunk k is loaded after SIGNAL k-2.
        e0 = errors;
        for (int i = 0; i < 16*N; i++) DB[i] = rnd(-15000, 15000);
        dma_load_ab(0, 0, 0, 16*N);                                         // y -> B rows 0..15
        for (int k = 0; k < 4; k++)
            for (int i = 0; i < 16*N; i++) EXP[k][i] = rnd(-15000, 15000);  // no saturation
        bfm.write(EVENT, 32'h0000_FF00);
        P = {i_cfg(16, 8, 8),                                       // 0: 16 x 8 = 16 rows
             i_loop(4, 4, PP_A | PP_C),                             // 1: 4 chunks, A and C ping/pong
             i_wait(EV_LOAD_A, 0),                                  // 2: chunk loaded?
             i_vec(OP_VADD, F_PP, MEM_C, 0, MEM_A, 0, MEM_B, 0),    // 3: C[0|256] = A[0|256] + y
             i_signal(0),                                           // 4: this half of A is free
             i_end()};                                              // 5
        load_prog();
        s0 = n_seq_start;
        load_chunk(0, 0);
        start_prog();
        load_chunk(1, 256);
        for (int k = 2; k < 4; k++) begin
            wait_sig(k - 1);
            load_chunk(k, (k & 1) * 256);
        end
        wait_end(ps, cyc);
        chk("18: PROG_STATUS = DONE, no SAT, depth 0", ps & 32'hFF, 32'h2);
        chk("18: no sequencer start (lanes only)", n_seq_start - s0, 0);
        bfm.read(SIG_COUNT, v);  chk("18: 4 chunks signalled", v, 4);
        for (int i = 0; i < 16*N; i++) begin
            EXP[0][i] = vref(1, 0, 0, EXP[2][i], DB[i]);            // chunk 2 (even pass) -> C[0]
            EXP[1][i] = vref(1, 0, 0, EXP[3][i], DB[i]);            // chunk 3 (odd pass)  -> C[256]
        end
        check_c("18a: chunk 2 + y, even pass -> C[0]",  0, 0,   16, N);
        check_c("18b: chunk 3 + y, odd pass -> C[256]", 1, 256, 16, N);
        if (errors == e0) $display("  PASS  18: VADD with PP in a 4-chunk stream, %0d cycles", cyc);
        bfm.write(EVENT, 32'h0000_FF00);

        // ---------------------------------------------------- 19: v2.8 VSHIFT (shifted row copy)
        e0 = errors;
        for (int i = 0; i < 80*N; i++) DA[i] = rnd(-30000, 30000);
        for (int i = 0; i < 8*N; i++)  DB[i] = rnd(-30000, 30000);
        dma_load_ab(0, 80*N, 0, 8*N);                       // source: A rows 0..79
        begin
            int ks[4] = '{0, 1, 7, 8};
            P = {i_cfg(8, 8, 8)};                           // 8 x 8 = 8 rows per VSHIFT
            for (int t = 0; t < 4; t++) P.push_back(i_vshift(0, MEM_C, 64*t, MEM_A, 0, ks[t]));
            P.push_back(i_end());
            load_prog();
            s0 = n_seq_start;
            run_prog(ps, cyc);
            chk("19: PROG_STATUS = DONE", ps & 32'hFF, 32'h2);
            chk("19: no sequencer start", n_seq_start - s0, 0);
            for (int t = 0; t < 4; t++) begin
                for (int i = 0; i < 8*N; i++) EXP[0][i] = DA[i + ks[t]];
                check_c($sformatf("19a: VSHIFT by %0d", ks[t]), 0, 64*t, 8, 8);
            end
            $display("  INFO  19a: 4 x VSHIFT of 8 rows (k = 0, 1, 7, 8): %0d cycles", cyc);
        end
        begin
            int ks[4] = '{3, 9, 15, 37};
            P = {i_cfg(8, 8, 8)};
            for (int t = 0; t < 4; t++) P.push_back(i_vshift(0, MEM_C, 64*t, MEM_A, 64, ks[t]));
            P.push_back(i_end());
            load_prog();
            run_prog(ps, cyc);
            chk("19b: PROG_STATUS = DONE", ps & 32'hFF, 32'h2);
            for (int t = 0; t < 4; t++) begin
                for (int i = 0; i < 8*N; i++) EXP[0][i] = DA[64*N + i + ks[t]];
                check_c($sformatf("19b: VSHIFT by %0d from row 64", ks[t]), 0, 64*t, 8, 8);
            end
        end
        // 64 rows, odd shift, destination B -> MOV to C for the check
        P = {i_cfg(64, 8, 8), i_vshift(0, MEM_B, 256, MEM_A, 8, 5), i_mov(MEM_C, 0, MEM_B, 256, 64), i_end()};
        load_prog();
        run_prog(ps, cyc);
        chk("19c: PROG_STATUS = DONE", ps & 32'hFF, 32'h2);
        for (int i = 0; i < 64*N; i++) EXP[0][i] = DA[8*N + i + 5];
        check_c("19c: 64-row VSHIFT by 5 into B", 0, 0, 64, 8);
        // ping/pong: two passes, source A[0|256], destination C[0|256]
        for (int i = 0; i < 16*N; i++) EXP[1][i] = DA[i + 3];
        for (int i = 0; i < 16*N; i++) DA[i] = rnd(-30000, 30000);
        dma_load_ab(256, 16*N, 0, 8*N);
        for (int i = 0; i < 8*N; i++) EXP[2][i] = DA[i + 3];
        P = {i_cfg(8, 8, 8),
             i_loop(2, 2, PP_A | PP_C),
             i_vshift(F_PP, MEM_C, 0, MEM_A, 0, 3),
             i_end()};
        load_prog();
        run_prog(ps, cyc);
        chk("19d: PROG_STATUS = DONE", ps & 32'hFF, 32'h2);
        check_c("19d: VSHIFT PP, even pass A[0]   -> C[0]",   1, 0,   8, 8);
        check_c("19d: VSHIFT PP, odd pass  A[256] -> C[256]", 2, 256, 8, 8);
        // exceptions
        P = {i_cfg(8, 8, 8), i_vshift(0, MEM_A, 128, MEM_A, 0, 1), i_end()};
        expect_fault("19e: VSHIFT source = destination memory", EXC_OPERAND, 1);
        P = {i_cfg(8, 8, 8), i_vshift(0, MEM_S, 0, MEM_A, 0, 1), i_end()};
        expect_fault("19f: VSHIFT into the scalar memory", EXC_OPERAND, 1);
        P = {i_cfg(8, 8, 8), i_vshift(F_Q15, MEM_C, 0, MEM_A, 0, 1), i_end()};
        expect_fault("19g: VSHIFT with a reserved flag", EXC_OPERAND, 1);
        P = {i_cfg(8, 8, 8), i_vshift(0, MEM_C, 0, MEM_A, 504, 1), i_end()};
        expect_fault("19h: VSHIFT reads past the end of A", EXC_SIZE, 1);
        P = {i_cfg(8, 8, 8), i_vshift(0, MEM_C, 0, MEM_A, 504, 8), i_end()};
        expect_fault("19i: VSHIFT k = 8 past the end of A", EXC_SIZE, 1);
        P = {i_cfg(8, 8, 8), i_vshift(0, MEM_C, 0, MEM_A, 504, 0), i_vshift(0, MEM_C, 64, MEM_A, 0, 255), i_end()};
        load_prog();
        run_prog(ps, cyc);
        chk("19j: k = 0 from the last slot and k = 255 run", ps & 32'hFF, 32'h2);
        if (errors == e0) $display("  PASS  19: VSHIFT");

        // ---------------------------------------------------- 20: complex Block-LMS beamformer
        // The stream program of sw/bf/bf_prog.c for 8 antennas and 8 beams, 3 blocks of
        // 16 snapshots. Matrix A: block ping 0 / pong 256, update constants at 128, zero
        // rows at 384. Matrix B: -I | Im w | Re w | -Im w | -I at 0, R at 40, [W; W; G1; G2]
        // at BF_U. Starts from random weights so every path carries non-zero values.
        e0 = errors;
        for (int k = 0; k < BF_NBK; k++)
            for (int i = 0; i < 32*BF_LC; i++) BFX[k][i] = rnd(-8000, 8000);
        for (int r = 0; r < 16; r++)
            for (int b = 0; b < 8; b++) BFW[r][b] = rnd(-8000, 8000);
        for (int m = 0; m < 8; m++)
            for (int b = 0; b < 8; b++) BFWN[m][b] = vref(2, 1'b0, 0, 0, BFW[m][b]);
        // A3 (16 x 64) = [I/2  I/2  -mu*I  mu*P] -> A rows 128..255; B rows 0..39
        for (int i = 0; i < 16*64; i++) DA[i] = 0;
        for (int r = 0; r < 16; r++) begin
            DA[r*64 + r]      = 16384;
            DA[r*64 + 16 + r] = 16384;
            DA[r*64 + 32 + r] = -BF_MU;
            if (r < 8) DA[r*64 + 48 + r + 8] = BF_MU;
            else       DA[r*64 + 48 + r - 8] = -BF_MU;
        end
        for (int i = 0; i < 40*N; i++) DB[i] = 0;
        for (int b = 0; b < 8; b++) begin
            DB[b*N + b]        = -32768;                        // rows 0..7   : -I
            DB[(32 + b)*N + b] = -32768;                        // rows 32..39 : -I
            for (int r = 0; r < 16; r++) DB[(8 + r)*N + b]  = BFW[r][b];
            for (int m = 0; m < 8; m++)  DB[(24 + m)*N + b] = BFWN[m][b];
        end
        dma_load_ab(128, 16*64, 0, 40*N);
        // 8 zero rows -> A rows 384..391 (VSUB 0 - Im w); W twice -> B rows BF_U ..
        for (int i = 0; i < 8*N; i++) DA[i] = 0;
        for (int r = 0; r < 16; r++)
            for (int b = 0; b < 8; b++) begin
                DB[r*N + b]        = BFW[r][b];
                DB[(16 + r)*N + b] = BFW[r][b];
            end
        dma_load_ab(384, 8*N, BF_U, 32*N);
        bfm.write(EVENT, 32'h0000_FF00);
        P = {i_loop(BF_NBK, 17, PP_A),                                    //  0
             i_wait(EV_LOAD_A, 0),                                        //  1 block arrived
             i_cfg(BF_LC, 8, 24),                                         //  2
             i_mmul(F_Q15 | F_TA | F_PP, 0, 0, 0),                        //  3 Re y - Re d
             i_mmul(F_Q15 | F_TA | F_PP, BF_LC, BF_LC, 16),               //  4 Im y - Im d
             i_mov(MEM_B, 40, MEM_C, 0, 2*BF_LC),                         //  5 R -> B
             i_cfg(16, 8, BF_LC),                                         //  6
             i_mmul(F_Q15 | F_PP, 256, BF_LC, 40),                        //  7 G1
             i_mmul(F_Q15 | F_PP, 272, BF_LC, 40 + BF_LC),                //  8 G2
             i_signal(0),                                                 //  9 A half free
             i_mov(MEM_B, BF_U + 32, MEM_C, 256, 32),                     // 10 G1, G2 -> B
             i_cfg(16, 8, 64),                                            // 11
             i_mmul(F_Q15, 384, 128, BF_U),                               // 12 new W
             i_mov(MEM_B, 8, MEM_C, 384, 16),                             // 13 W -> B rows 8..23
             i_cfg(8, 8, 8),                                              // 14
             i_vec(OP_VSUB, 0, MEM_B, 24, MEM_A, 384, MEM_C, 384),        // 15 -Im w -> B rows 24..31
             i_mov(MEM_B, BF_U, MEM_C, 384, 16),                          // 16
             i_mov(MEM_B, BF_U + 16, MEM_C, 384, 16),                     // 17 (end of the loop)
             i_end()};                                                    // 18
        load_prog();
        s0 = n_seq_start;
        bf_load_block(0, 0);
        start_prog();
        bf_load_block(1, 256);
        for (int k = 2; k < BF_NBK; k++) begin
            wait_sig(k - 1);
            bf_load_block(k, (k & 1) * 256);
        end
        wait_end(ps, cyc);
        chk("20: PROG_STATUS = DONE, depth 0 (SAT ignored)", ps & 32'hF7, 32'h2);
        chk("20: 5 MMULs per block", n_seq_start - s0, 5 * BF_NBK);
        bfm.read(SIG_COUNT, v);  chk("20: one SIGNAL per block", v, BF_NBK);
        for (int k = 0; k < BF_NBK; k++) bf_ref_block(k);
        for (int r = 0; r < 16; r++)
            for (int b = 0; b < 8; b++) EXP[0][r*N + b] = BFW[r][b];
        for (int n = 0; n < BF_LC; n++)
            for (int b = 0; b < 8; b++) begin
                EXP[1][n*N + b]           = BFRT[n][b];
                EXP[1][(BF_LC + n)*N + b] = BFRB[n][b];
            end
        check_c("20a: weights after 3 blocks (C rows 384..)", 0, 384, 16, N);
        check_c("20b: last block Re/Im y - d (C rows 0..)",  1, 0, 2*BF_LC, N);
        if (errors == e0) $display("  PASS  20: beamformer stream, 3 blocks x 8 beams, %0d cycles", cyc);
        bfm.write(EVENT, 32'h0000_FF00);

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
