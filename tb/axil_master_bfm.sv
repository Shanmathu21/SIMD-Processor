`timescale 1ns/1ps
// ============================================================================
// axil_master_bfm - AXI4-Lite master used by the testbenches in place of
// the Zynq PS (M_AXI_GP0). Call  u_bfm.write(addr, data)  and
// u_bfm.read(addr, data)  from the testbench.
// ============================================================================
module axil_master_bfm #(
    parameter AW = 12
)(
    input  wire          aclk,
    output reg  [AW-1:0] awaddr  = '0,
    output reg  [2:0]    awprot  = '0,
    output reg           awvalid = 1'b0,
    input  wire          awready,
    output reg  [31:0]   wdata   = '0,
    output reg  [3:0]    wstrb   = 4'hF,
    output reg           wvalid  = 1'b0,
    input  wire          wready,
    input  wire [1:0]    bresp,
    input  wire          bvalid,
    output reg           bready  = 1'b1,
    output reg  [AW-1:0] araddr  = '0,
    output reg  [2:0]    arprot  = '0,
    output reg           arvalid = 1'b0,
    input  wire          arready,
    input  wire [31:0]   rdata,
    input  wire [1:0]    rresp,
    input  wire          rvalid,
    output reg           rready  = 1'b1
);
    task automatic write(input [AW-1:0] a, input [31:0] d);
        int t;
        @(negedge aclk);
        awaddr = a;  wdata = d;  awvalid = 1'b1;  wvalid = 1'b1;
        t = 0;
        @(negedge aclk);
        while (!(awready && wready)) begin
            @(negedge aclk);
            t++;
            if (t > 1000) begin $display("AXIL BFM: write timeout @%h", a); $finish; end
        end
        @(negedge aclk);                 // handshake happened on the last posedge
        awvalid = 1'b0;  wvalid = 1'b0;
        while (bvalid) @(negedge aclk);
    endtask

    task automatic read(input [AW-1:0] a, output [31:0] d);
        int t;
        @(negedge aclk);
        araddr = a;  arvalid = 1'b1;
        t = 0;
        @(negedge aclk);
        while (!rvalid) begin
            @(negedge aclk);
            t++;
            if (t > 1000) begin $display("AXIL BFM: read timeout @%h", a); $finish; end
        end
        d = rdata;
        @(negedge aclk);
        arvalid = 1'b0;
    endtask
endmodule
