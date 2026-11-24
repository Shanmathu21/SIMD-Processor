`timescale 1ns/1ps
// ============================================================================
// mm_axis_loader - DMA MM2S stream -> Matrix A or Matrix B BRAM
//                                               (block "Stream loader")
//
// AXI DMA (MM2S, 128-bit stream) sends the matrix from DDR, one 128-bit beat
// = one BRAM row = 8 int16 values (element 0 in bits [15:0]).
//   load_arm  (pulse) : write pointer <= load_addr, rows_loaded <= 0
//   load_dest         : 0 -> Matrix A BRAM, 1 -> Matrix B BRAM
// Every accepted beat is written to the selected BRAM (port A) at the
// pointer, then the pointer increments. The stream is always accepted.
// Use transfer sizes that are a multiple of 16 bytes.
// ============================================================================
module mm_axis_loader #(
    parameter N     = 8,
    parameter DW    = 16,
    parameter DEPTH = 512
)(
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 aclk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF S_AXIS, ASSOCIATED_RESET aresetn" *)
    input  wire                      aclk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 aresetn RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire                      aresetn,
    // ---------------- control (from mm_axil_regs)
    input  wire                      load_arm,
    input  wire [$clog2(DEPTH)-1:0]  load_addr,
    input  wire                      load_dest,
    output reg  [15:0]               rows_loaded,
    // ---------------- AXI-Stream slave (from AXI DMA M_AXIS_MM2S)
    input  wire [N*DW-1:0]           s_axis_tdata,
    input  wire [N*DW/8-1:0]         s_axis_tkeep,
    input  wire                      s_axis_tlast,
    input  wire                      s_axis_tvalid,
    output wire                      s_axis_tready,
    // ---------------- BRAM_A write port (Matrix A BRAM, port A)
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_A CLK" *)
    (* X_INTERFACE_PARAMETER = "MASTER_TYPE OTHER,MEM_WIDTH 128,MEM_SIZE 8192,READ_LATENCY 1" *)
    output wire                      bram_a_clk,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_A RST" *)
    output wire                      bram_a_rst,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_A EN" *)
    output reg                       bram_a_en,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_A WE" *)
    output reg  [0:0]                bram_a_we,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_A ADDR" *)
    output reg  [$clog2(DEPTH)-1:0]  bram_a_addr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_A DIN" *)
    output reg  [N*DW-1:0]           bram_a_wrdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_A DOUT" *)
    input  wire [N*DW-1:0]           bram_a_rddata,
    // ---------------- BRAM_B write port (Matrix B BRAM, port A)
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_B CLK" *)
    (* X_INTERFACE_PARAMETER = "MASTER_TYPE OTHER,MEM_WIDTH 128,MEM_SIZE 8192,READ_LATENCY 1" *)
    output wire                      bram_b_clk,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_B RST" *)
    output wire                      bram_b_rst,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_B EN" *)
    output reg                       bram_b_en,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_B WE" *)
    output reg  [0:0]                bram_b_we,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_B ADDR" *)
    output reg  [$clog2(DEPTH)-1:0]  bram_b_addr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_B DIN" *)
    output reg  [N*DW-1:0]           bram_b_wrdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_B DOUT" *)
    input  wire [N*DW-1:0]           bram_b_rddata
);
    localparam AB = $clog2(DEPTH);
    wire rst = ~aresetn;

    reg [AB-1:0] ptr;
    wire         beat = s_axis_tvalid & s_axis_tready;

    assign s_axis_tready = aresetn;          // BRAM takes one row every clock
    assign bram_a_clk    = aclk;
    assign bram_a_rst    = 1'b0;
    assign bram_b_clk    = aclk;
    assign bram_b_rst    = 1'b0;

    always @(posedge aclk) begin
        if (rst) begin
            ptr <= {AB{1'b0}};  rows_loaded <= 16'd0;
            bram_a_en <= 1'b0;  bram_a_we <= 1'b0;  bram_a_addr <= 0;  bram_a_wrdata <= 0;
            bram_b_en <= 1'b0;  bram_b_we <= 1'b0;  bram_b_addr <= 0;  bram_b_wrdata <= 0;
        end else begin
            bram_a_en <= 1'b0;  bram_a_we <= 1'b0;
            bram_b_en <= 1'b0;  bram_b_we <= 1'b0;
            if (load_arm) begin
                ptr         <= load_addr;
                rows_loaded <= 16'd0;
            end else if (beat) begin
                if (!load_dest) begin
                    bram_a_en <= 1'b1;  bram_a_we <= 1'b1;
                    bram_a_addr <= ptr;  bram_a_wrdata <= s_axis_tdata;
                end else begin
                    bram_b_en <= 1'b1;  bram_b_we <= 1'b1;
                    bram_b_addr <= ptr;  bram_b_wrdata <= s_axis_tdata;
                end
                ptr         <= ptr + 1'b1;
                rows_loaded <= rows_loaded + 16'd1;
            end
        end
    end
endmodule
