`timescale 1ns/1ps
// ============================================================================
// bram_tdp_model - behavioural model of the Block Memory Generator IP as it
// is configured in the block design: True Dual Port, Stand Alone,
// WIDTH x DEPTH, no output registers (read latency 1), read-first.
// Simulation only.
// ============================================================================
module bram_tdp_model #(
    parameter WIDTH = 128,
    parameter DEPTH = 512
)(
    input  wire                      clka,
    input  wire                      ena,
    input  wire [0:0]                wea,
    input  wire [$clog2(DEPTH)-1:0]  addra,
    input  wire [WIDTH-1:0]          dina,
    output reg  [WIDTH-1:0]          douta,
    input  wire                      clkb,
    input  wire                      enb,
    input  wire [0:0]                web,
    input  wire [$clog2(DEPTH)-1:0]  addrb,
    input  wire [WIDTH-1:0]          dinb,
    output reg  [WIDTH-1:0]          doutb
);
    reg [WIDTH-1:0] mem [0:DEPTH-1];
    integer i;
    initial for (i = 0; i < DEPTH; i = i + 1) mem[i] = {WIDTH{1'b0}};

    always @(posedge clka)
        if (ena) begin
            douta <= mem[addra];
            if (wea[0]) mem[addra] <= dina;
        end

    always @(posedge clkb)
        if (enb) begin
            doutb <= mem[addrb];
            if (web[0]) mem[addrb] <= dinb;
        end
endmodule
