`timescale 1ns/1ps
// ============================================================================
// mm_accel_sim_top - simulation copy of the PL part of the v2.7 block design.
// v2.2: prog_ctrl sits between ctrl_regs and sequencer / write_back.
// v2.4: vector_unit (MOV) shares the compute-side BRAM ports through the
//       sequencer (A, B port B) and write_back (C port A).
// v2.5: vector instructions run on PE row 0 (vector_unit <-> pe_array lanes).
// v2.7: event / signal / loop status between ctrl_regs and prog_ctrl; the
//       loaders' load_done pulses are WAIT events 6 and 7.
//
// Same custom blocks and wiring as scripts/create_mm_bd.tcl, with
// bram_tdp_model in place of the three Block Memory Generator IPs.
// The DMAs and the Zynq PS are replaced by the testbench BFMs:
//   S_AXI    <- axil_master_bfm (PS M_AXI_GP0)
//   S_AXIS_A <- axis_master_bfm (DMA 0 MM2S, HP0)  -> stream_loader_a
//   S_AXIS_B <- axis_master_bfm (DMA 1 MM2S, HP2)  -> stream_loader_b
//   M_AXIS   -> axis_slave_bfm  (DMA 0 S2MM)       <- stream_unloader
// Simulation only - the real design is the block design.
// ============================================================================
module mm_accel_sim_top #(
    parameter N     = 8,
    parameter DW    = 16,
    parameter AW    = 48,
    parameter DEPTH = 512
)(
    input  wire              aclk,
    input  wire              aresetn,
    // AXI-Lite
    input  wire [11:0]       s_axi_awaddr,
    input  wire [2:0]        s_axi_awprot,
    input  wire              s_axi_awvalid,
    output wire              s_axi_awready,
    input  wire [31:0]       s_axi_wdata,
    input  wire [3:0]        s_axi_wstrb,
    input  wire              s_axi_wvalid,
    output wire              s_axi_wready,
    output wire [1:0]        s_axi_bresp,
    output wire              s_axi_bvalid,
    input  wire              s_axi_bready,
    input  wire [11:0]       s_axi_araddr,
    input  wire [2:0]        s_axi_arprot,
    input  wire              s_axi_arvalid,
    output wire              s_axi_arready,
    output wire [31:0]       s_axi_rdata,
    output wire [1:0]        s_axi_rresp,
    output wire              s_axi_rvalid,
    input  wire              s_axi_rready,
    // stream in A (DMA 0 MM2S)
    input  wire [N*DW-1:0]   sa_axis_tdata,
    input  wire [N*DW/8-1:0] sa_axis_tkeep,
    input  wire              sa_axis_tlast,
    input  wire              sa_axis_tvalid,
    output wire              sa_axis_tready,
    // stream in B (DMA 1 MM2S)
    input  wire [N*DW-1:0]   sb_axis_tdata,
    input  wire [N*DW/8-1:0] sb_axis_tkeep,
    input  wire              sb_axis_tlast,
    input  wire              sb_axis_tvalid,
    output wire              sb_axis_tready,
    // stream out (DMA 0 S2MM)
    output wire [N*DW-1:0]   m_axis_tdata,
    output wire [N*DW/8-1:0] m_axis_tkeep,
    output wire              m_axis_tlast,
    output wire              m_axis_tvalid,
    input  wire              m_axis_tready,
    output wire              irq
);
    localparam LB = $clog2(N);
    localparam AB = $clog2(DEPTH);
    localparam RW = N*DW;

    // ---------------- control nets
    // ctrl_regs -> prog_ctrl (r_*) -> sequencer / write_back (no prefix)
    wire          r_start, r_ta, r_qshift, busy_all, reg_done;
    wire [7:0]    r_dim_m, r_dim_n, r_dim_k;
    wire [AB-1:0] r_a_base, r_b_base, r_c_base;
    wire          start, busy, done, sat, ta, qshift;
    wire [7:0]    dim_m, dim_n, dim_k;
    wire [AB-1:0] a_base, b_base, c_base;
    // program mode (v2.2)
    wire          prog_run, prog_abort, imem_we, prog_running, prog_done, prog_fault;
    wire          prog_sat, prog_irq;
    wire [7:0]    imem_waddr, imem_raddr, prog_pc, exc_pc;
    wire [31:0]   imem_wdata, imem_rdata;
    wire [3:0]    exc_cause;
    // vector_unit (v2.4)
    wire [7:0]    prog_entry;
    wire          vu_start, vu_busy, vu_done;
    wire [1:0]    vu_src_mem, vu_dst_mem;
    wire [AB-1:0] vu_src_row, vu_dst_row;
    wire [AB:0]   vu_rows;
    // v2.5: vector instructions on PE row 0
    wire [2:0]    vu_op;
    wire          vu_q15, vu_sat, vmode, lane_v;
    wire [15:0]   vu_scalar;
    wire [1:0]    vu_y_mem;
    wire [AB-1:0] vu_y_row;
    wire [2:0]    vu_shift;      // v2.8 VSHIFT
    wire [N*DW-1:0] lane_x, lane_b;
    wire [N*AW-1:0] lane_c, lane_res;
    wire          lane_res_v;
    wire          vu_a_en, vu_a_we, vu_b_en, vu_b_we, vu_c_en, vu_c_we;
    wire [AB-1:0] vu_a_addr, vu_b_addr, vu_c_addr;
    wire [RW-1:0] vu_a_wdata, vu_b_wdata, vu_c_wdata, c_rddata;
    // events / signals / loops (v2.7)
    wire [7:0]    ev_inc, ev_clr, sig_clr, sig_flags;
    wire [31:0]   ev_count;
    wire [15:0]   sig_count;
    wire          prog_waiting, load_a_done, load_b_done;
    wire [2:0]    loop_depth;
    wire          load_a_arm, load_b_arm;
    wire [AB-1:0] load_a_addr, load_b_addr;
    wire [15:0]   rows_a, rows_b;
    wire          unload_go, unload_busy;
    wire [AB-1:0] unload_addr;
    wire [15:0]   unload_rows;

    // ---------------- datapath nets
    wire          feed_v, feed_first, feed_last, feed_ta;
    wire [LB-1:0] feed_pos;
    wire [RW-1:0] feed_a, feed_b, a_vec, b_vec;
    wire          mac_v, mac_first, mac_last, tile_ready;
    wire [LB-1:0] pe_rd_row;
    wire [N*AW-1:0] row_acc;
    wire          wb_v;
    wire [AB-1:0] wb_addr;

    // ---------------- BRAM port nets: <bram><port>_<signal>
    wire          aA_clk, aA_en, aB_clk, aB_en, bA_clk, bA_en, bB_clk, bB_en;
    wire          cA_clk, cA_en, cB_clk, cB_en;
    wire [0:0]    aA_we, aB_we, bA_we, bB_we, cA_we, cB_we;
    wire [AB-1:0] aA_addr, aB_addr, bA_addr, bB_addr, cA_addr, cB_addr;
    wire [RW-1:0] aA_din, aB_din, bA_din, bB_din, cA_din, cB_din;
    wire [RW-1:0] aA_dout, aB_dout, bA_dout, bB_dout, cA_dout, cB_dout;

    mm_axil_regs #(.N(N), .DEPTH(DEPTH), .CLK_MHZ(125)) ctrl_regs (
        .aclk(aclk), .aresetn(aresetn),
        .s_axi_awaddr(s_axi_awaddr), .s_axi_awprot(s_axi_awprot), .s_axi_awvalid(s_axi_awvalid),
        .s_axi_awready(s_axi_awready), .s_axi_wdata(s_axi_wdata), .s_axi_wstrb(s_axi_wstrb),
        .s_axi_wvalid(s_axi_wvalid), .s_axi_wready(s_axi_wready), .s_axi_bresp(s_axi_bresp),
        .s_axi_bvalid(s_axi_bvalid), .s_axi_bready(s_axi_bready), .s_axi_araddr(s_axi_araddr),
        .s_axi_arprot(s_axi_arprot), .s_axi_arvalid(s_axi_arvalid), .s_axi_arready(s_axi_arready),
        .s_axi_rdata(s_axi_rdata), .s_axi_rresp(s_axi_rresp), .s_axi_rvalid(s_axi_rvalid),
        .s_axi_rready(s_axi_rready),
        .start(r_start), .dim_m(r_dim_m), .dim_n(r_dim_n), .dim_k(r_dim_k),
        .a_base(r_a_base), .b_base(r_b_base), .c_base(r_c_base), .ta(r_ta), .qshift(r_qshift),
        .busy(busy_all), .done(reg_done), .sat(sat),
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
        .prog_irq(prog_irq), .irq(irq)
    );

    mm_prog_ctrl #(.N(N), .DEPTH(DEPTH), .IDEPTH(64)) prog_ctrl (
        .aclk(aclk), .aresetn(aresetn),
        .r_start(r_start), .r_dim_m(r_dim_m), .r_dim_n(r_dim_n), .r_dim_k(r_dim_k),
        .r_a_base(r_a_base), .r_b_base(r_b_base), .r_c_base(r_c_base),
        .r_ta(r_ta), .r_qshift(r_qshift),
        .start(start), .dim_m(dim_m), .dim_n(dim_n), .dim_k(dim_k),
        .a_base(a_base), .b_base(b_base), .c_base(c_base), .ta(ta), .qshift(qshift),
        .seq_busy(busy), .seq_done(done), .wb_sat(sat),
        .busy(busy_all), .reg_done(reg_done),
        .prog_run(prog_run), .prog_abort(prog_abort), .prog_entry(prog_entry),
        .imem_we(imem_we), .imem_waddr(imem_waddr), .imem_wdata(imem_wdata),
        .imem_raddr(imem_raddr), .imem_rdata(imem_rdata),
        .prog_running(prog_running), .prog_done(prog_done), .prog_fault(prog_fault),
        .prog_sat(prog_sat), .prog_pc(prog_pc), .exc_pc(exc_pc), .exc_cause(exc_cause),
        .prog_irq(prog_irq),
        .vu_start(vu_start), .vu_src_mem(vu_src_mem), .vu_src_row(vu_src_row),
        .vu_dst_mem(vu_dst_mem), .vu_dst_row(vu_dst_row), .vu_rows(vu_rows),
        .vu_op(vu_op), .vu_q15(vu_q15), .vu_scalar(vu_scalar),
        .vu_y_mem(vu_y_mem), .vu_y_row(vu_y_row), .vu_shift(vu_shift), .vu_sat(vu_sat),
        .vu_busy(vu_busy), .vu_done(vu_done),
        .ev_inc(ev_inc), .ev_clr(ev_clr), .load_a_done(load_a_done), .load_b_done(load_b_done),
        .sig_clr(sig_clr), .ev_count(ev_count), .sig_flags(sig_flags), .sig_count(sig_count),
        .prog_waiting(prog_waiting), .loop_depth(loop_depth)
    );

    mm_vector_unit #(.N(N), .DW(DW), .AW(AW), .DEPTH(DEPTH)) vector_unit (
        .aclk(aclk), .aresetn(aresetn),
        .vu_start(vu_start), .vu_src_mem(vu_src_mem), .vu_src_row(vu_src_row),
        .vu_dst_mem(vu_dst_mem), .vu_dst_row(vu_dst_row), .vu_rows(vu_rows),
        .vu_op(vu_op), .vu_q15(vu_q15), .vu_scalar(vu_scalar),
        .vu_y_mem(vu_y_mem), .vu_y_row(vu_y_row), .vu_shift(vu_shift), .vu_sat(vu_sat),
        .vu_busy(vu_busy), .vu_done(vu_done),
        .vmode(vmode), .lane_v(lane_v), .lane_x(lane_x), .lane_b(lane_b), .lane_c(lane_c),
        .lane_res(lane_res),
        .vu_a_en(vu_a_en), .vu_a_we(vu_a_we), .vu_a_addr(vu_a_addr), .vu_a_wdata(vu_a_wdata),
        .a_rddata(feed_a),
        .vu_b_en(vu_b_en), .vu_b_we(vu_b_we), .vu_b_addr(vu_b_addr), .vu_b_wdata(vu_b_wdata),
        .b_rddata(feed_b),
        .vu_c_en(vu_c_en), .vu_c_we(vu_c_we), .vu_c_addr(vu_c_addr), .vu_c_wdata(vu_c_wdata),
        .c_rddata(c_rddata)
    );

    mm_axis_loader #(.N(N), .DW(DW), .DEPTH(DEPTH)) stream_loader_a (
        .aclk(aclk), .aresetn(aresetn),
        .load_arm(load_a_arm), .load_addr(load_a_addr), .rows_loaded(rows_a), .load_done(load_a_done),
        .s_axis_tdata(sa_axis_tdata), .s_axis_tkeep(sa_axis_tkeep), .s_axis_tlast(sa_axis_tlast),
        .s_axis_tvalid(sa_axis_tvalid), .s_axis_tready(sa_axis_tready),
        .bram_clk(aA_clk), .bram_rst(), .bram_en(aA_en), .bram_we(aA_we), .bram_addr(aA_addr),
        .bram_wrdata(aA_din), .bram_rddata(aA_dout)
    );

    mm_axis_loader #(.N(N), .DW(DW), .DEPTH(DEPTH)) stream_loader_b (
        .aclk(aclk), .aresetn(aresetn),
        .load_arm(load_b_arm), .load_addr(load_b_addr), .rows_loaded(rows_b), .load_done(load_b_done),
        .s_axis_tdata(sb_axis_tdata), .s_axis_tkeep(sb_axis_tkeep), .s_axis_tlast(sb_axis_tlast),
        .s_axis_tvalid(sb_axis_tvalid), .s_axis_tready(sb_axis_tready),
        .bram_clk(bA_clk), .bram_rst(), .bram_en(bA_en), .bram_we(bA_we), .bram_addr(bA_addr),
        .bram_wrdata(bA_din), .bram_rddata(bA_dout)
    );

    mm_tile_ctrl #(.N(N), .DW(DW), .DEPTH(DEPTH)) sequencer (
        .aclk(aclk), .aresetn(aresetn),
        .start(start), .dim_m(dim_m), .dim_n(dim_n), .dim_k(dim_k),
        .a_base(a_base), .b_base(b_base), .c_base(c_base), .ta(ta),
        .busy(busy), .done(done),
        .bram_a_clk(aB_clk), .bram_a_rst(), .bram_a_en(aB_en), .bram_a_we(aB_we), .bram_a_addr(aB_addr),
        .bram_a_wrdata(aB_din), .bram_a_rddata(aB_dout),
        .bram_b_clk(bB_clk), .bram_b_rst(), .bram_b_en(bB_en), .bram_b_we(bB_we), .bram_b_addr(bB_addr),
        .bram_b_wrdata(bB_din), .bram_b_rddata(bB_dout),
        .feed_v(feed_v), .feed_pos(feed_pos), .feed_first(feed_first), .feed_last(feed_last),
        .feed_ta(feed_ta), .feed_a(feed_a), .feed_b(feed_b),
        .tile_ready(tile_ready), .pe_rd_row(pe_rd_row),
        .wb_v(wb_v), .wb_addr(wb_addr),
        .vu_a_en(vu_a_en), .vu_a_we(vu_a_we), .vu_a_addr(vu_a_addr), .vu_a_wdata(vu_a_wdata),
        .vu_b_en(vu_b_en), .vu_b_we(vu_b_we), .vu_b_addr(vu_b_addr), .vu_b_wdata(vu_b_wdata)
    );

    mm_transpose_feed #(.N(N), .DW(DW)) transpose_feed (
        .aclk(aclk), .aresetn(aresetn), .ta(feed_ta),
        .in_v(feed_v), .in_pos(feed_pos), .in_first(feed_first), .in_last(feed_last),
        .a_row(feed_a), .b_row(feed_b),
        .a_vec(a_vec), .b_vec(b_vec), .mac_v(mac_v), .mac_first(mac_first), .mac_last(mac_last)
    );

    mm_pe_array #(.N(N), .DW(DW), .AW(AW)) pe_array_8x8 (
        .aclk(aclk), .aresetn(aresetn),
        .a_vec(a_vec), .b_vec(b_vec), .mac_v(mac_v), .mac_first(mac_first), .mac_last(mac_last),
        .pe_rd_row(pe_rd_row), .row_acc(row_acc), .tile_ready(tile_ready),
        .vmode(vmode), .lane_v(lane_v), .lane_x(lane_x), .lane_b(lane_b), .lane_c(lane_c),
        .lane_res(lane_res), .lane_res_v(lane_res_v)
    );

    mm_writeback #(.N(N), .DW(DW), .AW(AW), .DEPTH(DEPTH)) write_back (
        .aclk(aclk), .aresetn(aresetn),
        .start(start), .qshift(qshift), .wb_v(wb_v), .wb_addr(wb_addr), .row_acc(row_acc), .sat(sat),
        .bram_c_clk(cA_clk), .bram_c_rst(), .bram_c_en(cA_en), .bram_c_we(cA_we), .bram_c_addr(cA_addr),
        .bram_c_wrdata(cA_din), .bram_c_rddata(cA_dout),
        .vu_c_en(vu_c_en), .vu_c_we(vu_c_we), .vu_c_addr(vu_c_addr), .vu_c_wdata(vu_c_wdata),
        .c_rddata(c_rddata)
    );

    mm_axis_unloader #(.N(N), .DW(DW), .DEPTH(DEPTH)) stream_unloader (
        .aclk(aclk), .aresetn(aresetn),
        .unload_go(unload_go), .unload_addr(unload_addr), .unload_rows(unload_rows),
        .unload_busy(unload_busy),
        .bram_c_clk(cB_clk), .bram_c_en(cB_en), .bram_c_we(cB_we), .bram_c_addr(cB_addr),
        .bram_c_wrdata(cB_din), .bram_c_rddata(cB_dout),
        .m_axis_tdata(m_axis_tdata), .m_axis_tkeep(m_axis_tkeep), .m_axis_tlast(m_axis_tlast),
        .m_axis_tvalid(m_axis_tvalid), .m_axis_tready(m_axis_tready)
    );

    // ---------------- the three BRAMs (Block Memory Generator in the BD)
    bram_tdp_model #(.WIDTH(RW), .DEPTH(DEPTH)) bram_a (
        .clka(aA_clk), .ena(aA_en), .wea(aA_we), .addra(aA_addr), .dina(aA_din), .douta(aA_dout),
        .clkb(aB_clk), .enb(aB_en), .web(aB_we), .addrb(aB_addr), .dinb(aB_din), .doutb(aB_dout));
    bram_tdp_model #(.WIDTH(RW), .DEPTH(DEPTH)) bram_b (
        .clka(bA_clk), .ena(bA_en), .wea(bA_we), .addra(bA_addr), .dina(bA_din), .douta(bA_dout),
        .clkb(bB_clk), .enb(bB_en), .web(bB_we), .addrb(bB_addr), .dinb(bB_din), .doutb(bB_dout));
    bram_tdp_model #(.WIDTH(RW), .DEPTH(DEPTH)) bram_c (
        .clka(cA_clk), .ena(cA_en), .wea(cA_we), .addra(cA_addr), .dina(cA_din), .douta(cA_dout),
        .clkb(cB_clk), .enb(cB_en), .web(cB_we), .addrb(cB_addr), .dinb(cB_din), .doutb(cB_dout));
endmodule
