`timescale 1ns/1ps
// ============================================================================
// mm_axis_unloader - Matrix C BRAM -> DMA S2MM stream
//                                               (block "stream_unloader")
//
//   unload_go (pulse) : send unload_rows rows starting at unload_addr
// Each BRAM row becomes one 128-bit beat (element 0 in bits [15:0]);
// TLAST is set on the last row so the S2MM transfer completes.
// Arm the DMA S2MM channel first; the block waits while TREADY is low.
// ============================================================================
module mm_axis_unloader #(
    parameter N     = 8,
    parameter DW    = 16,
    parameter DEPTH = 512
)(
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 aclk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF M_AXIS, ASSOCIATED_RESET aresetn" *)
    input  wire                      aclk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 aresetn RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire                      aresetn,
    // ---------------- control (from mm_axil_regs)
    input  wire                      unload_go,
    input  wire [$clog2(DEPTH)-1:0]  unload_addr,
    input  wire [15:0]               unload_rows,
    output wire                      unload_busy,
    // ---------------- BRAM_C read port (Matrix C BRAM, port B)
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_C CLK" *)
    (* X_INTERFACE_PARAMETER = "MASTER_TYPE OTHER,MEM_WIDTH 128,MEM_SIZE 8192,READ_LATENCY 1" *)
    output wire                      bram_c_clk,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_C RST" *)
    output wire                      bram_c_rst,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_C EN" *)
    output wire                      bram_c_en,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_C WE" *)
    output wire [0:0]                bram_c_we,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_C ADDR" *)
    output wire [$clog2(DEPTH)-1:0]  bram_c_addr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_C DIN" *)
    output wire [N*DW-1:0]           bram_c_wrdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:bram:1.0 BRAM_C DOUT" *)
    input  wire [N*DW-1:0]           bram_c_rddata,
    // ---------------- AXI-Stream master (to AXI DMA S_AXIS_S2MM)
    output wire [N*DW-1:0]           m_axis_tdata,
    output wire [N*DW/8-1:0]         m_axis_tkeep,
    output wire                      m_axis_tlast,
    output reg                       m_axis_tvalid,
    input  wire                      m_axis_tready
);
    localparam AB = $clog2(DEPTH);
    wire rst = ~aresetn;

    localparam [1:0] U_IDLE = 2'd0, U_RD = 2'd1, U_CAP = 2'd2, U_SEND = 2'd3;
    reg [1:0]      st;
    reg [AB-1:0]   ptr;
    reg [15:0]     left;
    reg [N*DW-1:0] obuf;

    assign unload_busy   = (st != U_IDLE);
    assign bram_c_clk    = aclk;
    assign bram_c_rst    = 1'b0;
    assign bram_c_en     = unload_busy;
    assign bram_c_we     = 1'b0;
    assign bram_c_addr   = ptr;                  // address held while reading
    assign bram_c_wrdata = {N*DW{1'b0}};

    assign m_axis_tdata  = obuf;
    assign m_axis_tkeep  = {(N*DW/8){1'b1}};
    assign m_axis_tlast  = (left == 16'd1);

    always @(posedge aclk) begin
        if (rst) begin
            st <= U_IDLE;  m_axis_tvalid <= 1'b0;  ptr <= {AB{1'b0}};  left <= 16'd0;
            obuf <= {N*DW{1'b0}};
        end else begin
            case (st)
                U_IDLE: if (unload_go && unload_rows != 16'd0) begin
                    ptr  <= unload_addr;
                    left <= unload_rows;
                    st   <= U_RD;
                end
                U_RD:   st <= U_CAP;                 // BRAM samples ptr at this edge
                U_CAP: begin                         // read data valid now
                    obuf          <= bram_c_rddata;
                    m_axis_tvalid <= 1'b1;
                    st            <= U_SEND;
                end
                U_SEND: if (m_axis_tready) begin
                    m_axis_tvalid <= 1'b0;
                    ptr           <= ptr + 1'b1;
                    left          <= left - 16'd1;
                    st            <= (left == 16'd1) ? U_IDLE : U_RD;
                end
            endcase
        end
    end
endmodule
