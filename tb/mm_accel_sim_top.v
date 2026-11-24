`timescale 1ns/1ps
// ============================================================================
// mm_accel_sim_top - simulation copy of the PL part of the block design.
//
// It wires the same custom blocks exactly as scripts/create_mm_bd.tcl does,
// with bram_tdp_model in place of the three Block Memory Generator IPs.
// The AXI DMA and Zynq PS are replaced by the testbench BFMs:
//   S_AXI   <- axil_master_bfm (PS M_AXI_GP0)
//   S_AXIS  <- axis_master_bfm (DMA MM2S)
//   M_AXIS  -> axis_slave_bfm  (DMA S2MM)
// Simulation only - the real design is the block design.
// ============================================================================
module mm_accel_sim_top #(
    parameter N     = 8,
    parameter DW    = 16,
    parameter AW    = 48,
    parameter DEPTH = 512,
    parameter SLOTS = 32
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
    // stream in (DMA MM2S)
    input  wire [N*DW-1:0]   s_axis_tdata,
    input  wire [N*DW/8-1:0] s_axis_tkeep,
    input  wire              s_axis_tlast,
    input  wire              s_axis_tvalid,
    output wire              s_axis_tready,
    // stream out (DMA S2MM)
    output wire [N*DW-1:0]   m_axis_tdata,
    output wire [N*DW/8-1:0] m_axis_tkeep,
    output wire              m_axis_tlast,
    output wire              m_axis_tvalid,
    input  wire              m_axis_tready,
    output wire              irq
);
    localparam LB = $clog2(N);
    localparam SB = $clog2(SLOTS);
    localparam AB = $clog2(DEPTH);
    localparam RW = N*DW;

    // ---------------- control nets (regs <-> blocks)
    wire          start, busy, done, sat, ta, qshift;
    wire [7:0]    dim_m, dim_n, dim_k;
    wire [AB-1:0] a_base, b_base, c_base;
    wire          load_arm, load_dest;
    wire [AB-1:0] load_addr;
    wire [15:0]   rows_loaded;
    wire          unload_go, unload_busy;
    wire [AB-1:0] unload_addr;
    wire [15:0]   unload_rows;

    // ---------------- datapath nets
    wire          lut_wr_v, lut_wr_ta;
    wire [LB-1:0] lut_wr_row;
    wire [SB-1:0] lut_wr_slot, lut_rd_slot;
    wire [RW-1:0] lut_wr_a, lut_wr_b;
    wire [N*N*DW-1:0] a_all, b_all;
    wire          pe_fire, pe_shift, pe_mac_v, pe_mac_first, pe_busy;
    wire [LB-1:0] pe_rd_row;
    wire [N*AW-1:0] row_acc;
    wire          wb_v;
    wire [AB-1:0] wb_addr;

    // ---------------- BRAM port nets: <bram>_<port>_<signal>
    wire          aA_clk, aA_en, aB_clk, aB_en, bA_clk, bA_en, bB_clk, bB_en;
    wire          cA_clk, cA_en, cB_clk, cB_en;
    wire [0:0]    aA_we, aB_we, bA_we, bB_we, cA_we, cB_we;
    wire [AB-1:0] aA_addr, aB_addr, bA_addr, bB_addr, cA_addr, cB_addr;
    wire [RW-1:0] aA_din, aB_din, bA_din, bB_din, cA_din, cB_din;
    wire [RW-1:0] aA_dout, aB_dout, bA_dout, bB_dout, cA_dout, cB_dout;

    mm_axil_regs #(.N(N), .DEPTH(DEPTH)) mm_regs (
        .aclk(aclk), .aresetn(aresetn),
        .s_axi_awaddr(s_axi_awaddr), .s_axi_awprot(s_axi_awprot), .s_axi_awvalid(s_axi_awvalid),
        .s_axi_awready(s_axi_awready), .s_axi_wdata(s_axi_wdata), .s_axi_wstrb(s_axi_wstrb),
        .s_axi_wvalid(s_axi_wvalid), .s_axi_wready(s_axi_wready), .s_axi_bresp(s_axi_bresp),
        .s_axi_bvalid(s_axi_bvalid), .s_axi_bready(s_axi_bready), .s_axi_araddr(s_axi_araddr),
        .s_axi_arprot(s_axi_arprot), .s_axi_arvalid(s_axi_arvalid), .s_axi_arready(s_axi_arready),
        .s_axi_rdata(s_axi_rdata), .s_axi_rresp(s_axi_rresp), .s_axi_rvalid(s_axi_rvalid),
        .s_axi_rready(s_axi_rready),
        .start(start), .dim_m(dim_m), .dim_n(dim_n), .dim_k(dim_k),
        .a_base(a_base), .b_base(b_base), .c_base(c_base), .ta(ta), .qshift(qshift),
        .busy(busy), .done(done), .sat(sat),
        .load_arm(load_arm), .load_addr(load_addr), .load_dest(load_dest), .rows_loaded(rows_loaded),
        .unload_go(unload_go), .unload_addr(unload_addr), .unload_rows(unload_rows),
        .unload_busy(unload_busy), .irq(irq)
    );

    mm_axis_loader #(.N(N), .DW(DW), .DEPTH(DEPTH)) mm_loader (
        .aclk(aclk), .aresetn(aresetn),
        .load_arm(load_arm), .load_addr(load_addr), .load_dest(load_dest), .rows_loaded(rows_loaded),
        .s_axis_tdata(s_axis_tdata), .s_axis_tkeep(s_axis_tkeep), .s_axis_tlast(s_axis_tlast),
        .s_axis_tvalid(s_axis_tvalid), .s_axis_tready(s_axis_tready),
        .bram_a_clk(aA_clk), .bram_a_en(aA_en), .bram_a_we(aA_we), .bram_a_addr(aA_addr),
        .bram_a_wrdata(aA_din), .bram_a_rddata(aA_dout),
        .bram_b_clk(bA_clk), .bram_b_en(bA_en), .bram_b_we(bA_we), .bram_b_addr(bA_addr),
        .bram_b_wrdata(bA_din), .bram_b_rddata(bA_dout)
    );

    mm_tile_ctrl #(.N(N), .DW(DW), .DEPTH(DEPTH), .SLOTS(SLOTS)) mm_tile (
        .aclk(aclk), .aresetn(aresetn),
        .start(start), .dim_m(dim_m), .dim_n(dim_n), .dim_k(dim_k),
        .a_base(a_base), .b_base(b_base), .c_base(c_base), .ta(ta),
        .busy(busy), .done(done),
        .bram_a_clk(aB_clk), .bram_a_en(aB_en), .bram_a_we(aB_we), .bram_a_addr(aB_addr),
        .bram_a_wrdata(aB_din), .bram_a_rddata(aB_dout),
        .bram_b_clk(bB_clk), .bram_b_en(bB_en), .bram_b_we(bB_we), .bram_b_addr(bB_addr),
        .bram_b_wrdata(bB_din), .bram_b_rddata(bB_dout),
        .lut_wr_v(lut_wr_v), .lut_wr_row(lut_wr_row), .lut_wr_slot(lut_wr_slot),
        .lut_wr_ta(lut_wr_ta), .lut_wr_a(lut_wr_a), .lut_wr_b(lut_wr_b), .lut_rd_slot(lut_rd_slot),
        .pe_fire(pe_fire), .pe_shift(pe_shift), .pe_mac_v(pe_mac_v), .pe_mac_first(pe_mac_first),
        .pe_rd_row(pe_rd_row), .pe_busy(pe_busy),
        .wb_v(wb_v), .wb_addr(wb_addr)
    );

    mm_lutram_buf #(.N(N), .DW(DW), .SLOTS(SLOTS)) mm_lutram (
        .aclk(aclk),
        .lut_wr_v(lut_wr_v), .lut_wr_row(lut_wr_row), .lut_wr_slot(lut_wr_slot),
        .lut_wr_ta(lut_wr_ta), .lut_wr_a(lut_wr_a), .lut_wr_b(lut_wr_b),
        .lut_rd_slot(lut_rd_slot), .a_all(a_all), .b_all(b_all)
    );

    mm_pe_array #(.N(N), .DW(DW), .AW(AW)) mm_pe_arr (
        .aclk(aclk), .aresetn(aresetn),
        .a_all(a_all), .b_all(b_all),
        .pe_fire(pe_fire), .pe_shift(pe_shift), .pe_mac_v(pe_mac_v), .pe_mac_first(pe_mac_first),
        .pe_rd_row(pe_rd_row), .row_acc(row_acc), .pe_busy(pe_busy)
    );

    mm_writeback #(.N(N), .DW(DW), .AW(AW), .DEPTH(DEPTH)) mm_wb (
        .aclk(aclk), .aresetn(aresetn),
        .start(start), .qshift(qshift), .wb_v(wb_v), .wb_addr(wb_addr), .row_acc(row_acc), .sat(sat),
        .bram_c_clk(cA_clk), .bram_c_en(cA_en), .bram_c_we(cA_we), .bram_c_addr(cA_addr),
        .bram_c_wrdata(cA_din), .bram_c_rddata(cA_dout)
    );

    mm_axis_unloader #(.N(N), .DW(DW), .DEPTH(DEPTH)) mm_unloader (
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
