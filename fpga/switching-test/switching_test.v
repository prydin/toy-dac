`timescale 1ns / 1ps
`default_nettype none

module switching_test (
    input wire ext_clk2,
    output wire ext_clk1_enable,
    output wire ext_clk2_enable,
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) output reg dac_out_l = 1'b0,
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) output reg dac_out_ln = 1'b1,
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) output reg dac_out_r = 1'b0,
    (* IOB = "TRUE", DONT_TOUCH = "TRUE" *) output reg dac_out_rn = 1'b1
);
    reg [2:0] divider = 3'b000;

    assign ext_clk1_enable = 1'b0;
    assign ext_clk2_enable = 1'b1;

    always @(posedge ext_clk2) begin
        divider <= divider + 1'b1;
        dac_out_l <= divider[2];
        dac_out_ln <= ~divider[2];
        dac_out_r <= divider[2];
        dac_out_rn <= ~divider[2];
    end
endmodule

`default_nettype wire
